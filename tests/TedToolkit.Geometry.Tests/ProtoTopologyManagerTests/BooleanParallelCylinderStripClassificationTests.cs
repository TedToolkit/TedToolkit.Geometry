// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the pinned solidcore-ops Boolean rod fixture for the wall-classification stage.

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class BooleanParallelCylinderStripClassificationTests
{
    private const double Radius = 5;
    private const double Base = -30;
    private const double FirstX = 26;
    private const double ContactX = FirstX + 2 * Radius;

    [Test]
    [Arguments(1.5e-5, 1e-5, false)]
    [Arguments(1.5e-5, 2e-5, true)]
    [Arguments(1.99e-5, 1e-5, true)]
    [Arguments(1.99e-5, 2e-5, false)]
    public async Task Should_classify_each_imprinted_wall_by_the_other_solids_region(double overlap, double zone, bool swap)
    {
        var (a, b, imprints) = FindSections(overlap, zone, swap);
        await Assert.That(imprints.Edges.Length).IsEqualTo(6);
        var classified = Brep.ClassifyBooleanFaces(imprints, zone);

        await CheckWall(classified.First, b);
        await CheckWall(classified.Second, a);

        static async Task CheckWall(BooleanFragmentBody fragments, Brep opposite)
        {
            var body = fragments.Body;
            var walls = ReadWalls(body);
            var strip = walls[0];
            await Assert.That(walls.Length).IsEqualTo(3);
            await Assert.That(body.GetFaceArea(strip)).IsLessThan(2d);
            await Assert.That(fragments.Locations[strip.Index]).IsEqualTo(BooleanFaceLocation.Inside);
            await Assert.That(walls.Skip(1).All(id => fragments.Locations[id.Index] == BooleanFaceLocation.Outside)).IsTrue();
            await Assert.That(body.TryGetParallelCylinderStripWitness(strip, opposite, out var witness)).IsTrue();
            await Assert.That(witness.Z).IsEqualTo(0d).Within(1e-10);
            var label = (CylinderFaceLabel)body.GetFace(strip).SurfaceLabel!;
            var sign = label.Frame.Origin.X == FirstX ? 1 : -1;
            await Assert.That(witness.X).IsEqualTo(label.Frame.Origin.X + sign * (Radius + .002)).Within(1e-10);
            var region = opposite.ClassifyPoint(witness).Region;
            await Assert.That(region.HasValue && !opposite.GetRegion(region.Value).IsVoid).IsTrue();
        }
    }

    [Test]
    [Arguments(1e-5, Base, false)]
    [Arguments(2e-5, Base, true)]
    [Arguments(2.1e-5, Base, false)]
    [Arguments(1.5e-5, Base + 1, false)]
    public async Task Should_require_the_pinned_contact_band_and_opposing_wall_height(double overlap, double otherBase, bool expected)
    {
        var (stripBody, strip) = ReadImprintedStrip();
        var other = Rod(ContactX - overlap, otherBase);

        await Assert.That(stripBody.TryGetParallelCylinderStripWitness(strip, other, out _)).IsEqualTo(expected);
    }

    [Test]
    public async Task Should_refuse_a_nearly_straight_spline_ruling_that_leaves_the_line()
    {
        var (body, strip) = ReadImprintedStrip();
        var opposite = Rod(ContactX - 1.5e-5);
        var edges = body.Edges.ToArray();
        var ruling = body.GetFaceEdgeIds(strip).First(id => edges[id.Index].Curve is BSplineCurve { Degree: > 2 });
        var spatial = edges[ruling.Index];
        var form = ((BSplineCurve)spatial.Curve).Extract(spatial.Interval);
        var controls = form.ControlPoints.ToArray();
        controls[1] = controls[1].Along(new Vector3d(0, 1, 0), 1e-6);
        edges[ruling.Index] = spatial with { Curve = new BSplineCurve(form.Degree, controls, form.Knots, form.Weights) };
        var bowed = new Brep(body.Vertices.ToArray(), edges, body.Loops.ToArray(), body.Faces.ToArray(), body.Shells.ToArray(),
            body.Regions.ToArray(), body.Tolerance);

        await Assert.That(body.TryGetParallelCylinderStripWitness(strip, opposite, out _)).IsTrue();
        await Assert.That(bowed.TryGetParallelCylinderStripWitness(strip, opposite, out _)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_a_distorted_full_chart_at_large_height_despite_its_exact_middle_ring()
    {
        var (body, strip, _, opposite) = ReadTranslatedStrip();
        var faces = opposite.Faces.ToArray();
        var wall = Array.FindIndex(faces, face => face.SurfaceLabel is CylinderFaceLabel);
        var face = faces[wall];
        var form = face.NurbsForm;
        var controls = form.ControlPoints.ToArray();
        var weights = form.Weights.ToArray();
        var slot = Array.FindIndex(weights, weight => weight < .9);
        slot -= slot % 2;
        var label = (CylinderFaceLabel)face.SurfaceLabel!;
        var axis = label.Frame.ZAxis;
        var offset = controls[slot].OffsetFrom(label.Frame.Origin);
        if (!offset.Subtract(axis.Scale(offset.Dot(axis))).TryNormalizeDirection(out var radial))
            throw new InvalidOperationException("The angular control needs a radial direction.");
        // Equal weights and opposing control shifts preserve the midpoint ring. At this height the old row gate admits both shifts.
        controls[slot] = controls[slot].Along(radial, 5e-7);
        controls[slot + 1] = controls[slot + 1].Along(radial, -5e-7);
        var warped = new BSplineSurface(form.DegreeU, form.DegreeV, controls, form.KnotsU, form.KnotsV, weights);
        var u = form.ActiveSurfaceBounds.U.Evaluate(.125);
        var middle = form.ActiveSurfaceBounds.V.Midpoint;
        var far = warped.Evaluate(u, form.ActiveSurfaceBounds.V.Min);
        var rowGap = controls[slot + 1].OffsetFrom(controls[slot]).Cross(axis).Length;
        var oldRowLimit = Math.Min(2e-5 / 8, CertifiedGeometry.Gamma(32) * controls[slot + 1].MaximumMagnitude);
        await Assert.That(rowGap).IsGreaterThan(5e-7).And.IsLessThan(oldRowLimit);
        await Assert.That(warped.Evaluate(u, middle).OffsetFrom(form.Evaluate(u, middle)).Length).IsLessThan(1e-12);
        await Assert.That(Math.Abs(far.OffsetFrom(label.Frame.Origin).Cross(axis).Length - Radius)).IsGreaterThan(1e-7);
        faces[wall] = new(warped, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute, face.ModeledDomain, label);
        var mislabeled = new Brep(opposite.Vertices.ToArray(), opposite.Edges.ToArray(), opposite.Loops.ToArray(), faces,
            opposite.Shells.ToArray(), opposite.Regions.ToArray(), opposite.Tolerance);

        await Assert.That(body.TryGetParallelCylinderStripWitness(strip, opposite, out _)).IsTrue();
        await Assert.That(body.TryGetParallelCylinderStripWitness(strip, mislabeled, out _)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_a_transverse_bow_after_a_large_axial_translation()
    {
        var (exact, strip, target, opposite) = ReadTranslatedStrip();
        var edges = exact.Edges.ToArray();
        var original = edges[target.Index];
        var line = (LineSegment3d)original.Curve;
        Point3d[] controls = [line.Start, line.Evaluate(1d / 3).Along(new(1, 0, 0), 5e-5),
            line.Evaluate(2d / 3).Along(new(-1, 0, 0), 5e-5), line.End];
        var bent = new BSplineCurve(3, controls, [0, 0, 0, 0, 1, 1, 1, 1]);
        edges[target.Index] = original with { Curve = bent };
        var bowed = new Brep(exact.Vertices.ToArray(), edges, exact.Loops.ToArray(), exact.Faces.ToArray(), exact.Shells.ToArray(),
            exact.Regions.ToArray(), exact.Tolerance);

        await Assert.That(Math.Abs(bent.Evaluate(.5).X - line.Evaluate(.5).X)).IsLessThan(1e-12);
        await Assert.That(Math.Abs(bent.Evaluate(.25).X - line.Evaluate(.25).X)).IsGreaterThan(1e-5);
        await Assert.That(exact.TryGetParallelCylinderStripWitness(strip, opposite, out _)).IsTrue();
        await Assert.That(bowed.TryGetParallelCylinderStripWitness(strip, opposite, out _)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_a_tilt_that_changes_overlap_across_the_contact_limit()
    {
        const double initialOverlap = 1.001e-5;
        const double tilt = 5e-10;
        var (body, strip) = ReadImprintedStrip();
        var parallel = Rod(ContactX - initialOverlap);
        var antiparallel = Rod(ContactX - initialOverlap, Base + 60, reverseAxis: true);
        var inclined = Rod(ContactX - initialOverlap, tilt: tilt);
        var wall = inclined.Faces.ToArray().Select(face => face.SurfaceLabel).OfType<CylinderFaceLabel>().Single();
        var measuredOverlap = 2 * wall.Radius - Math.Abs(wall.Frame.Origin.X - FirstX);
        var sweep = 60 * wall.Frame.ZAxis.X;

        await Assert.That(measuredOverlap).IsGreaterThan(Brep.DefaultTolerance);
        await Assert.That(measuredOverlap - sweep).IsLessThan(Brep.DefaultTolerance);
        await Assert.That(sweep).IsLessThan(Brep.DefaultTolerance / 256);
        await Assert.That(body.TryGetParallelCylinderStripWitness(strip, parallel, out _)).IsTrue();
        await Assert.That(body.TryGetParallelCylinderStripWitness(strip, antiparallel, out _)).IsTrue();
        await Assert.That(body.TryGetParallelCylinderStripWitness(strip, inclined, out _)).IsFalse();
    }

    private static (Brep Body, BrepFaceId Strip, BrepEdgeId Ruling, Brep Opposite) ReadTranslatedStrip()
    {
        var (body, strip) = ReadImprintedStrip();
        var shift = Transform3d.Identity.Translate(new(0, 0, 1e9));
        var translated = body.Transform(shift);
        var opposite = Rod(ContactX - 1.5e-5).Transform(shift);
        var sourceLabel = (CylinderFaceLabel)body.GetFace(strip).SurfaceLabel!;
        var label = (CylinderFaceLabel)translated.GetFace(strip).SurfaceLabel!;
        var edges = translated.Edges.ToArray();
        BrepEdgeId? ruling = null;
        foreach (var id in body.GetFaceEdgeIds(strip))
        {
            var old = body.GetEdge(id);
            var edge = edges[id.Index];
            var a = translated.GetVertex(edge.StartVertex!.Value).Point;
            var b = translated.GetVertex(edge.EndVertex!.Value).Point;
            if (Math.Abs(a.Z - b.Z) > 1)
            {
                ruling ??= id;
                edges[id.Index] = edge with { Curve = new LineSegment3d(a, b), Interval = new(0, 1) };
                continue;
            }

            // Preserve the known exact arcs through the translation without extracting knots at their large height.
            var form = ((BSplineCurve)old.Curve).Extract(old.Interval);
            var originalFrame = sourceLabel.Frame.Translate(new(0, 0, body.GetVertex(old.StartVertex!.Value).Point.Z - sourceLabel.Frame.Origin.Z));
            var section = ConicSectionForm.FromSpline(new Circle3d(originalFrame, Radius), form)!.Value;
            var frame = label.Frame.Translate(new(0, 0, a.Z - label.Frame.Origin.Z));
            var angles = section.Angles;
            if (section.IsReversed)
            {
                if (!Frame3d.TryReadOrthonormalAxes(frame.Origin, frame.XAxis, frame.YAxis.Scale(-1), out frame))
                    throw new InvalidOperationException("The reversed rim chart could not be represented.");
                angles = new(-angles.Max, -angles.Min);
            }
            edges[id.Index] = edge with { Curve = new CircularArc3d(new Circle3d(frame, Radius), angles.Min, angles.Max), Interval = angles };
        }

        var target = ruling ?? throw new InvalidOperationException("The strip has no axial ruling.");
        var exact = new Brep(translated.Vertices.ToArray(), edges, translated.Loops.ToArray(),
            translated.Faces.ToArray(), translated.Shells.ToArray(), translated.Regions.ToArray(), translated.Tolerance);
        return (exact, strip, target, opposite);
    }

    private static (Brep First, Brep Second, ProtoBodyFaceIntersections Imprints) FindSections(double overlap, double zone, bool swap = false)
    {
        var first = Rod(FirstX);
        var second = Rod(ContactX - overlap);
        if (swap)
            (first, second) = (second, first);
        return (first, second, ProtoTopologyManager.IntersectBodyFaces(first, second, zone, applyBooleanStripRules: true));
    }

    private static (Brep Body, BrepFaceId Strip) ReadImprintedStrip()
    {
        var (first, second, imprints) = FindSections(1.5e-5, 2e-5);
        var (source, _) = imprints.Topology.ImprintFaceSections(first, second, imprints.Edges.AsSpan());
        return (source.Body, ReadWalls(source.Body)[0]);
    }

    private static BrepFaceId[] ReadWalls(Brep body) => Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
        .Where(id => body.GetFace(id).SurfaceLabel is CylinderFaceLabel).OrderBy(id => body.GetFaceArea(id)).ToArray();

    private static Brep Rod(double x, double bottom = Base, double tilt = 0, bool reverseAxis = false)
    {
        var (sine, cosine) = Math.SinCos(.6131);
        var (lean, upright) = Math.SinCos(tilt);
        var across = new Vector3d(-sine * upright, cosine, sine * lean);
        if (!Frame3d.TryCreateOrthonormal(new(x, 0, bottom), new(cosine * upright, sine, -cosine * lean),
                reverseAxis ? across.Scale(-1) : across, out var frame))
            throw new InvalidOperationException("The source cylinder frame could not be represented.");
        return BrepConverter.ToKernel(BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(frame, Radius, 60)), validateTopology: true);
    }
}
