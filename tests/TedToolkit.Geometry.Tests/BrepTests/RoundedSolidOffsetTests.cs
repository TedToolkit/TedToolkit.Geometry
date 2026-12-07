using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class RoundedSolidOffsetTests
{
    /// <summary>Verifies the pinned outward offset of a rectangular block with exact edge and corner radii.</summary>
    [Test]
    public async Task Should_build_the_rounded_normal_offset_of_a_box()
    {
        const double length = 30, width = 20, height = 10, distance = 1;
        var source = BoxRecord();
        var record = BrepOperations.OffsetSolidWithRoundedEdges(source, distance);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var rounded = BrepConverter.ToKernel(record, validateTopology: true);

        await Assert.That(rounded.IsManifoldSolid).IsTrue();
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length)).IsEqualTo((26, 48, 24));
        var faces = rounded.Faces.ToArray();
        await Assert.That(faces.Count(face => face.Plane is not null)).IsEqualTo(6);
        await Assert.That(faces.Count(face => face.SurfaceLabel is CylinderFaceLabel { Radius: distance })).IsEqualTo(12);
        await Assert.That(faces.Count(face => face.SurfaceLabel is BallPatchLabel { Radius: distance })).IsEqualTo(8);

        var sourceArea = 2 * (length * width + width * height + height * length);
        var volume = length * width * height + sourceArea * distance
            + Math.PI * (length + width + height) * distance * distance
            + 4d / 3 * Math.PI * distance * distance * distance;
        await Assert.That(rounded.GetVolume(1e-8)).IsEqualTo(volume).Within(1e-4);
        await Assert.That(source.Faces.Length).IsEqualTo(6);
        await Assert.That(BrepOperations.Measure(source).Volume).IsEqualTo(length * width * height).Within(1e-8);
    }

    /// <summary>Compares expanded rectangular solids with archived native geometry of equivalent rounded boxes.</summary>
    [Test]
    [Arguments("regular", 6d, 8d, 10d, 1.25)]
    [Arguments("shallow", 11d, 7d, 3d, .875)]
    public async Task Should_match_archived_equivalent_rounded_box_geometry(string key,
        double outerLength, double outerWidth, double outerHeight, double radius)
    {
        // This archived fixture captures all-edge rounding of the outer box, not the offset operation.
        var native = await SolidCoreReference.ReadObservations("rounded_boxes", "TEDTOOLKIT_ROUNDED_BOXES_SOLIDCORE_REFERENCE");
        var frame = Frame3d.Identity;
        if (key == "shallow")
            await Assert.That(Frame3d.TryCreate(new(-13, 4, 8), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var inner = frame.Translate(frame.XAxis.Add(frame.YAxis).Add(frame.ZAxis).Scale(radius));
        var source = BrepPrimitives.CreateBox(inner, outerLength - 2 * radius, outerWidth - 2 * radius, outerHeight - 2 * radius);
        var record = BrepOperations.OffsetSolidWithRoundedEdges(BrepConverter.ToRecord(source), radius);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var expected = native[key];

        await Assert.That((record.Vertices.Length, record.Edges.Length, record.Faces.Length, record.Regions.Length))
            .IsEqualTo(((int)expected[0], (int)expected[1], (int)expected[2], (int)expected[3]));
        var measured = BrepOperations.Measure(record, 1e-8);
        await Assert.That(measured.SurfaceArea).IsEqualTo(expected[7]).Within(1e-5);
        await Assert.That(measured.Volume).IsEqualTo(expected[8]).Within(1e-5);

        var rounded = BrepConverter.ToKernel(record, validateTopology: true);
        var samples = native[$"{key}-samples"];
        await Assert.That(samples.Length).IsEqualTo(3 * rounded.Faces.Length);
        for (var index = 0; index < samples.Length; index += 3)
        {
            var local = new Point3d(samples[index] - frame.Origin.X, samples[index + 1] - frame.Origin.Y,
                samples[index + 2] - frame.Origin.Z);
            var witness = rounded.ClosestPointTo(frame.ToWorld(local), 1e-7);
            await Assert.That(witness.HasValue).IsTrue();
            await Assert.That(witness!.Value.Distance).IsEqualTo(0d).Within(1e-7);
        }
    }

    /// <summary>Admits a round radius that fits the expanded box and exceeds half the original shortest side.</summary>
    [Test]
    public async Task Should_fit_the_rounds_to_the_expanded_box()
    {
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 2, 4, 6));
        var rounded = BrepOperations.OffsetSolidWithRoundedEdges(source, 3);
        var body = BrepConverter.ToKernel(rounded, validateTopology: true);

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(26);
        var witness = body.ClosestPointTo(new Point3d(-3, 2, 3), 1e-7);
        await Assert.That(witness.HasValue).IsTrue();
        await Assert.That(witness!.Value.Distance).IsEqualTo(0d).Within(1e-7);
    }

    /// <summary>Refuses the zero, inward, nonfinite and oversized distances outside this outward operation.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(-1d)]
    [Arguments(double.NaN)]
    [Arguments(double.PositiveInfinity)]
    [Arguments(1_000_001d)]
    public async Task Should_refuse_distances_outside_the_outward_offset_contract(double distance) =>
        await Assert.That(() => BrepOperations.OffsetSolidWithRoundedEdges(BoxRecord(), distance))
            .Throws<ArgumentOutOfRangeException>();

    /// <summary>Refuses a sheet before constructing any offset geometry.</summary>
    [Test]
    public async Task Should_refuse_a_sheet()
    {
        var sheet = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 30, 20));
        await Assert.That(() => BrepOperations.OffsetSolidWithRoundedEdges(sheet, 1)).Throws<ArgumentException>();
    }

    /// <summary>Refuses a cone whose apex needs a separate round construction.</summary>
    [Test]
    public async Task Should_refuse_a_cone_with_an_apex()
    {
        var cone = BrepConverter.ToRecord(BrepPrimitives.CreateCone(Frame3d.Identity, 5, 0, 8));
        await Assert.That(() => BrepOperations.OffsetSolidWithRoundedEdges(cone, 1)).Throws<NotSupportedException>();
    }

    /// <summary>Refuses a radius that cannot be resolved at the requested modeling tolerance.</summary>
    [Test]
    public async Task Should_refuse_a_round_radius_at_the_modeling_tolerance() =>
        await Assert.That(() => BrepOperations.OffsetSolidWithRoundedEdges(BoxRecord(), .01, tolerance: .01))
            .Throws<ArithmeticException>();

    /// <summary>Verifies the two exact rim bands, shared seams and displaced face attributes.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_offset_a_right_circular_cylinder_with_two_exact_rim_bands(bool transformed)
    {
        const double radius = 2.5, height = 3, distance = .5;
        var frame = Frame3d.Identity;
        if (transformed)
            await Assert.That(Frame3d.TryCreate(new(-13, 4, 8), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var source = BrepPrimitives.CreateCylinder(frame, radius, height)
            .WithFaceMassAttribute(new(0), new(1, .1))
            .WithFaceMassAttribute(new(1), new(2, .2))
            .WithFaceMassAttribute(new(2), new(3, .3));
        var result = BrepOperations.OffsetSolidWithRoundedEdges(BrepConverter.ToRecord(source), distance);
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var rounded = BrepConverter.ToKernel(result, validateTopology: true);

        await Assert.That(rounded.IsManifoldSolid).IsTrue();
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length)).IsEqualTo((5, 7, 4));
        var faces = rounded.Faces.ToArray();
        await Assert.That(faces.Count(face => face.Plane is not null)).IsEqualTo(2);
        await Assert.That(faces.Count(face => face.SurfaceLabel is CylinderFaceLabel)).IsEqualTo(1);
        var wall = faces.Single(face => face.SurfaceLabel is CylinderFaceLabel);
        await Assert.That(wall.MassAttribute).IsEqualTo(new BrepFaceMassAttribute(1, .1));
        var disks = faces.Where(face => face.Plane is not null).OrderBy(face => frame.ToLocal(face.Plane!.Origin).Z).ToArray();
        await Assert.That(disks[0].MassAttribute).IsEqualTo(new BrepFaceMassAttribute(2, .2));
        await Assert.That(disks[1].MassAttribute).IsEqualTo(new BrepFaceMassAttribute(3, .3));

        // The archived observation measures one inserted rim fillet on a sharp R=3, H=4 cylinder.
        // Its rim band matches either of the two bands in this offset after axial alignment.
        var archived = await SolidCoreReference.ReadObservations("ring_insertion", "TEDTOOLKIT_RING_INSERTION_REFERENCE");
        var bands = Enumerable.Range(0, faces.Length).Where(index => faces[index].SurfaceLabel is TorusFaceLabel).ToArray();
        await Assert.That(bands.Length).IsEqualTo(2);
        foreach (var index in bands)
        {
            var band = faces[index];
            var torus = (TorusFaceLabel)band.SurfaceLabel!;
            await Assert.That(torus.MajorRadius).IsEqualTo(radius).Within(1e-10);
            await Assert.That(torus.MinorRadius).IsEqualTo(distance).Within(1e-10);
            await Assert.That(band.MassAttribute.HasValue).IsFalse();
            await Assert.That(rounded.GetFaceArea(new(index), 1e-8)).IsEqualTo(archived["cylinder"][3]).Within(1e-6);
        }
        foreach (var face in faces.Where(face => face.SurfaceLabel is CylinderFaceLabel or TorusFaceLabel))
        {
            var loop = rounded.GetLoop(face.Loops[0]);
            var uses = loop.Edges.ToArray();
            await Assert.That(uses.Length).IsEqualTo(4);
            await Assert.That(uses[1].Edge).IsEqualTo(uses[3].Edge);
            await Assert.That(uses[1].IsReversed).IsEqualTo(!uses[3].IsReversed);
        }
        await Assert.That(rounded.GetVolume(1e-8)).IsEqualTo(RoundedCylinderVolume(radius, height, distance)).Within(1e-5);
    }

    /// <summary>Checks the outer quarter bands when the round radius exceeds the original cylinder radius.</summary>
    [Test]
    public async Task Should_keep_the_outer_rim_bands_clear_of_the_axis()
    {
        const double radius = 2, height = 5, distance = 3;
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, radius, height));
        var record = BrepOperations.OffsetSolidWithRoundedEdges(source, distance);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var rounded = BrepConverter.ToKernel(record, validateTopology: true);

        await Assert.That(rounded.IsManifoldSolid).IsTrue();
        await Assert.That(rounded.GetVolume(1e-8)).IsEqualTo(RoundedCylinderVolume(radius, height, distance)).Within(1e-5);
        var diagonal = distance / Math.Sqrt(2);
        var witness = rounded.ClosestPointTo(new Point3d(radius + diagonal, 0, -diagonal), 1e-7);
        await Assert.That(witness.HasValue).IsTrue();
        await Assert.That(witness!.Value.Distance).IsEqualTo(0d).Within(1e-7);
    }

    /// <summary>Checks the rounded frustum using its parallel-body measures and original cap and rim geometry.</summary>
    [Test]
    [Arguments(5d, 3d, false)]
    [Arguments(3d, 5d, true)]
    public async Task Should_round_a_disk_capped_frustum(double bottomRadius, double topRadius, bool placed)
    {
        const double height = 4, distance = .75;
        const double wallTolerance = 1e-8, bottomTolerance = 2e-8, topTolerance = 3e-8;
        var frame = Frame3d.Identity;
        if (placed)
            await Assert.That(Frame3d.TryCreate(new(-13, 4, 8), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var source = BrepPrimitives.CreateCone(frame, bottomRadius, topRadius, height)
            .WithFaceMassAttribute(new(0), new(1, .1))
            .WithFaceMassAttribute(new(1), new(2, .2))
            .WithFaceMassAttribute(new(2), new(3, .3));
        var input = BrepConverter.ToRecord(source);
        input = input with
        {
            Faces = input.Faces.SetItem(0, input.Faces[0] with { Tolerance = wallTolerance })
                .SetItem(1, input.Faces[1] with { Tolerance = bottomTolerance })
                .SetItem(2, input.Faces[2] with { Tolerance = topTolerance }),
        };
        var record = BrepOperations.OffsetSolidWithRoundedEdges(input, distance);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var rounded = BrepConverter.ToKernel(record, validateTopology: true);

        await Assert.That(rounded.IsManifoldSolid).IsTrue();
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length)).IsEqualTo((5, 7, 4));
        var outwardAngle = Math.Atan2(bottomRadius - topRadius, height);
        var lowerTurn = Math.PI / 2 + outwardAngle;
        var upperTurn = Math.PI / 2 - outwardAngle;
        var sideLength = double.Hypot(height, topRadius - bottomRadius);
        var startArea = Math.PI * (bottomRadius * bottomRadius + topRadius * topRadius + (bottomRadius + topRadius) * sideLength);
        var startVolume = Math.PI * height * (bottomRadius * bottomRadius + bottomRadius * topRadius + topRadius * topRadius) / 3;
        // The conical flank contributes pi * height to integrated mean curvature.
        var integratedMeanCurvature = Math.PI * (height + bottomRadius * lowerTurn + topRadius * upperTurn);
        var volume = startVolume + startArea * distance + integratedMeanCurvature * distance * distance +
            4 * Math.PI / 3 * distance * distance * distance;
        var area = startArea + 2 * integratedMeanCurvature * distance + 4 * Math.PI * distance * distance;
        await Assert.That(rounded.GetVolume(1e-8)).IsEqualTo(volume).Within(2e-5);
        await Assert.That(rounded.GetSurfaceArea(1e-8)).IsEqualTo(area).Within(2e-5);

        var faces = rounded.Faces.ToArray();
        var wall = faces.Single(face => face.SurfaceLabel is ConeFaceLabel);
        await Assert.That(wall.MassAttribute).IsEqualTo(new BrepFaceMassAttribute(1, .1));
        await Assert.That(wall.Tolerance).IsEqualTo(wallTolerance);
        var caps = faces.Where(face => face.Plane is not null).OrderBy(face => frame.ToLocal(face.Plane!.Origin).Z).ToArray();
        await Assert.That(caps[0].MassAttribute).IsEqualTo(new BrepFaceMassAttribute(2, .2));
        await Assert.That(caps[1].MassAttribute).IsEqualTo(new BrepFaceMassAttribute(3, .3));
        await Assert.That(caps[0].Tolerance).IsEqualTo(bottomTolerance);
        await Assert.That(caps[1].Tolerance).IsEqualTo(topTolerance);
        await Assert.That(frame.ToLocal(caps[0].Plane!.Origin).Z).IsEqualTo(-distance).Within(1e-9);
        await Assert.That(frame.ToLocal(caps[1].Plane!.Origin).Z).IsEqualTo(height + distance).Within(1e-9);

        var bands = faces.Select((face, index) => (Face: face, Index: index))
            .Where(item => item.Face.SurfaceLabel is TorusFaceLabel)
            .OrderBy(item => frame.ToLocal(((TorusFaceLabel)item.Face.SurfaceLabel!).Frame.Origin).Z).ToArray();
        await Assert.That(bands.Length).IsEqualTo(2);
        var zNormal = Math.Sin(outwardAngle);
        await Assert.That(rounded.GetFaceArea(new(bands[0].Index), 1e-8))
            .IsEqualTo(2 * Math.PI * distance * (bottomRadius * lowerTurn + distance * (1 + zNormal))).Within(2e-5);
        await Assert.That(rounded.GetFaceArea(new(bands[1].Index), 1e-8))
            .IsEqualTo(2 * Math.PI * distance * (topRadius * upperTurn + distance * (1 - zNormal))).Within(2e-5);
        await Assert.That(bands.All(item => !item.Face.MassAttribute.HasValue)).IsTrue();

        double[] fractions = [.23, .68];
        foreach (var face in faces)
        {
            var uses = rounded.GetLoop(face.Loops[0]).Edges.ToArray();
            if (face.SurfaceLabel is ConeFaceLabel or TorusFaceLabel)
            {
                await Assert.That(uses.Length).IsEqualTo(4);
                await Assert.That(uses[1].Edge).IsEqualTo(uses[3].Edge);
                await Assert.That(uses[1].IsReversed).IsEqualTo(!uses[3].IsReversed);
            }
            foreach (var use in uses)
            {
                var edge = rounded.GetEdge(use.Edge);
                foreach (var fraction in fractions)
                {
                    var parameter = edge.Interval.Evaluate(fraction);
                    var uv = use.ParameterCurve.Evaluate(parameter);
                    await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(edge.Curve.Evaluate(parameter)).Length).IsLessThan(1e-8);
                }
            }
        }
        var seam = frame.ToWorld(new Point3d(bottomRadius, 0, -distance));
        await Assert.That(rounded.Vertices.ToArray().Any(vertex => vertex.Point.OffsetFrom(seam).Length < 1e-8)).IsTrue();
    }

    /// <summary>Compares the upper rim with the archived native fillet on the equivalent expanded frustum.</summary>
    [Test]
    public async Task Should_match_the_archived_fillet_on_the_expanded_frustum_rim()
    {
        const double sharpBottom = 5, sharpTop = 3, sharpHeight = 4, distance = .5;
        var slope = (sharpTop - sharpBottom) / sharpHeight;
        var slant = double.Hypot(1, slope);
        // Moving the original flank and both disks out produces the archived sharp frustum.
        var bottom = sharpBottom - distance * (slant - slope);
        var top = sharpTop - distance * (slant + slope);
        var frame = Frame3d.Identity.Translate(new(0, 0, distance));
        var source = BrepPrimitives.CreateCone(frame, bottom, top, sharpHeight - 2 * distance);
        var rounded = BrepConverter.ToKernel(BrepOperations.OffsetSolidWithRoundedEdges(BrepConverter.ToRecord(source), distance));
        var rim = rounded.Faces.ToArray().Select((face, index) => (Face: face, Index: index)).Single(item =>
            item.Face.SurfaceLabel is TorusFaceLabel torus && Math.Abs(torus.Frame.Origin.Z - (sharpHeight - distance)) < 1e-9);
        var native = await SolidCoreReference.ReadObservations("ring_insertion", "TEDTOOLKIT_RING_INSERTION_REFERENCE");
        await Assert.That(rounded.GetFaceArea(new(rim.Index), 1e-8)).IsEqualTo(native["frustum"][3]).Within(2e-6);
    }

    private static double RoundedCylinderVolume(double radius, double height, double distance)
    {
        var wide = radius + distance;
        return Math.PI * wide * wide * height + 2 * Math.PI * radius * radius * distance
            + Math.PI * Math.PI * radius * distance * distance + 4d / 3 * Math.PI * distance * distance * distance;
    }

    private static BrepRecord BoxRecord() => BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 30, 20, 10));
}
