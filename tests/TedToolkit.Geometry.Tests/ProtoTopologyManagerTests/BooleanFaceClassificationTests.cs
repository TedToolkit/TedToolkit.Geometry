namespace TedToolkit.Geometry.Tests;

internal sealed class BooleanFaceClassificationTests
{
    private const double Tolerance = 1e-5;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_combine_partially_coincident_cylinder_sectors_in_both_orders(bool swap)
    {
        const double tolerance = 5e-6;
        var a = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 2, 10, 85);
        var b = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(0, 0, 1)), 2, 2, 35, 110);
        var (first, second) = swap ? (b, a) : (a, b);
        var intersections = ProtoTopologyManager.IntersectBodyFaces(first, second, tolerance, applyBooleanStripRules: true);
        await Assert.That(intersections.CoincidentFaces.Length).IsEqualTo(1);
        var classified = Brep.ClassifyBooleanFaces(intersections, tolerance);
        foreach (var fragment in new[] { classified.First, classified.Second })
        {
            var coincident = fragment.Locations.Select((location, index) => (location, index))
                .Where(entry => entry.location == BooleanFaceLocation.SameBoundary).ToArray();
            await Assert.That(coincident.Length).IsEqualTo(1);
            await Assert.That(fragment.Body.GetFaceArea(new(coincident[0].index))).IsEqualTo(5 * Math.PI / 9).Within(1e-8);
        }

        var native = await SolidCoreReference.ReadObservations("legacy_procedural_blends", "TEDTOOLKIT_LEGACY_PROCEDURAL_BLENDS_REFERENCE");
        var expected = native[swap ? "swapped-cylinder-sectors" : "overlapping-cylinder-sectors"];
        var station = 0;
        foreach (var operation in new[] { BrepBooleanOperation.Union, BrepBooleanOperation.Intersection, BrepBooleanOperation.Difference })
        {
            var result = Brep.Boolean(first, second, operation, tolerance);
            await Assert.That(result.IsManifoldSolid).IsEqualTo(expected[station++] == 1);
            await Assert.That(result.CheckTopology().Length).IsEqualTo(0);
            await Assert.That(result.GetSurfaceArea(1e-8)).IsEqualTo(expected[station++]).Within(1e-7);
            await Assert.That(result.GetVolume()).IsEqualTo(expected[station++]).Within(1e-7);
            foreach (var face in result.Faces.ToArray())
                foreach (var loop in face.Loops.ToArray().Select(result.GetLoop))
                    for (var i = 0; i < loop.TrimCount; i++)
                    {
                        var trim = loop.GetTrim(i);
                        if (trim.Edge is not { } id)
                            continue;
                        var guide = result.GetEdge(id);
                        foreach (var fraction in new[] { .15, .37, .63, .85 })
                        {
                            var t = double.Lerp(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd, fraction);
                            var uv = trim.ParameterCurve.Evaluate(t);
                            var spatial = face.Surface.Evaluate(uv.X, uv.Y);
                            await Assert.That(spatial.OffsetFrom(guide.Curve.Evaluate(guide.Interval.Evaluate(fraction))).Length)
                                .IsLessThan(tolerance);
                        }
                    }
        }
        await Assert.That(first.Faces.Length).IsEqualTo(5);
        await Assert.That(second.Faces.Length).IsEqualTo(5);
    }

    [Test]
    [Arguments("corner")]
    [Arguments("double-loop")]
    [Arguments("nested")]
    [Arguments("disjoint")]
    public async Task Should_select_positioned_and_oriented_faces_matching_the_native_boolean_boundaries(string key)
    {
        var (a, b) = key == "nested"
            ? (BrepPrimitives.CreateBox(Frame3d.Identity, 8, 9, 10),
                BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(2, 3, 4)), 2, 3, 4))
            : IntersectBodyFacesTests.Operands(key);
        var intersections = ProtoTopologyManager.IntersectBodyFaces(a, b, Tolerance);
        var classified = Brep.ClassifyBooleanFaces(intersections, Tolerance);
        await CheckInteriorWitnesses(classified.First, b);
        await CheckInteriorWitnesses(classified.Second, a);

        var values = new List<double>();
        foreach (var operation in new[] { BrepBooleanOperation.Union, BrepBooleanOperation.Intersection, BrepBooleanOperation.Difference })
        {
            var selected = classified.SelectBoundary(operation);
            var first = Measure(classified.First.Body, selected.First);
            var second = Measure(classified.Second.Body, selected.Second);
            values.AddRange([selected.First.Length + selected.Second.Length, first.Area + second.Area, first.Flux + second.Flux]);
            if (key == "nested" && operation == BrepBooleanOperation.Difference)
            {
                await Assert.That(second.Flux).IsEqualTo(-b.GetVolume()).Within(1e-10);
                await Assert.That(selected.Second.Length).IsEqualTo(b.Faces.Length);
            }
        }

        var pinned = (await CurvatureSampleReference.Read())[$"boolean-face-selection-{key}"];
        await SurfaceControlNetEditTests.CheckValues(values.ToArray(), pinned, 1e-8);
        await Assert.That(a.Faces.Length).IsEqualTo(6);
        await Assert.That(b.Faces.Length).IsEqualTo(6);
    }

    private static (double Area, double Flux) Measure(Brep body, IEnumerable<BrepFaceUse> uses)
    {
        var area = 0d;
        var flux = 0d;
        foreach (var use in uses)
        {
            if (!body.TryGetFaceInteriorPoint(use.Face, out var sample) ||
                !body.TryGetFaceNormalAtUv(use, sample.SurfaceParameters, out var normal))
                throw new InvalidOperationException($"Selected face {use.Face.Index} needs an oriented interior point.");
            var faceArea = body.GetFaceArea(use.Face);
            area += faceArea;
            flux += normal.Direction.Dot(sample.Point.OffsetFrom(default)) * faceArea / 3;
        }
        return (area, flux);
    }

    private static async Task CheckInteriorWitnesses(BooleanFragmentBody source, Brep other)
    {
        for (var i = 0; i < source.Locations.Length; i++)
        {
            var face = new BrepFaceId(i);
            await Assert.That(source.MaterialSides[i].HasValue).IsTrue();
            await Assert.That(source.Body.TryGetFaceInteriorPoint(face, out var sample)).IsTrue();
            var hit = other.ClassifyPoint(sample.Point, tolerance: Tolerance);
            await Assert.That(hit.Region.HasValue).IsTrue();
            var expected = other.GetRegion(hit.Region!.Value).IsVoid ? BooleanFaceLocation.Outside : BooleanFaceLocation.Inside;
            await Assert.That(source.Locations[i]).IsEqualTo(expected);
        }
    }
}
