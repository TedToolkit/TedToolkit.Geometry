// Replays the canonical spherical bore and rim areas from SolidCore's solidcore-ops/src/offset/tests.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class RoundedSphericalBoreOffsetTests
{
    /// <summary>Checks the pinned unit offset, per-face areas, positive volume, and displaced face attributes.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_round_a_spherical_bore_with_two_exact_torus_bands(bool transformed)
    {
        var frame = Frame3d.Identity;
        if (transformed)
            await Assert.That(Frame3d.TryCreate(new(-13, 4, 8), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var source = CreateBore(frame);
        await Assert.That((source.Faces.Length, source.Edges.Length, source.Vertices.Length)).IsEqualTo((2, 4, 2));
        var record = BrepOperations.OffsetSolidWithRoundedEdges(source, 1);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var rounded = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!, validateTopology: true);

        await Assert.That(rounded.IsManifoldSolid).IsTrue();
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length)).IsEqualTo((4, 8, 4));
        await Assert.That(rounded.CheckTopology()).IsEmpty();
        await Assert.That(rounded.Tolerance).IsEqualTo(source.Tolerance ?? Brep.DefaultTolerance);
        var turn = Math.PI - Math.Atan2(4, 3);
        var tubeArea = 2 * Math.PI * (3 * turn - .8);
        double[] areas = [2 * Math.PI * 6 * 9.6, tubeArea, 2 * Math.PI * 2 * 8, tubeArea];
        double[] trimFractions = [.23, .68];
        for (var i = 0; i < areas.Length; i++)
        {
            await Assert.That(rounded.GetFaceArea(new(i), 1e-8)).IsEqualTo(areas[i]).Within(2e-5);
            var face = rounded.GetFace(new(i));
            var loop = rounded.GetLoop(face.Loops[0]);
            var trims = loop.Edges.ToArray();
            await Assert.That(trims.Length).IsEqualTo(loop.TrimCount);
            await Assert.That(trims[1].Edge).IsEqualTo(trims[3].Edge);
            await Assert.That(trims[1].IsReversed).IsEqualTo(!trims[3].IsReversed);
            foreach (var trim in trims)
            {
                var edge = rounded.GetEdge(trim.Edge);
                await Assert.That(trim.ParameterCurve.DomainStart).IsEqualTo(edge.Interval.Min);
                await Assert.That(trim.ParameterCurve.DomainEnd).IsEqualTo(edge.Interval.Max);
                // Both curves use the intrinsic edge parameter. IsReversed only changes loop traversal.
                foreach (var fraction in trimFractions)
                {
                    var t = edge.Interval.Evaluate(fraction);
                    var uv = trim.ParameterCurve.Evaluate(t);
                    var point = face.Surface.Evaluate(uv.X, uv.Y);
                    await Assert.That(point.OffsetFrom(edge.Curve.Evaluate(t)).Length).IsLessThan(1e-8);
                }
            }
        }
        await Assert.That(rounded.GetVolume(1e-8)).IsEqualTo(2 * Math.PI * (332d / 3 + 3 * turn)).Within(2e-5);
        await Assert.That(rounded.GetFace(new(0)).MassAttribute).IsEqualTo(new BrepFaceMassAttribute(1, .1));
        await Assert.That(rounded.GetFace(new(2)).MassAttribute).IsEqualTo(new BrepFaceMassAttribute(2, .2));
        await Assert.That(rounded.GetFace(new(0)).Tolerance).IsEqualTo(1e-7);
        await Assert.That(rounded.GetFace(new(2)).Tolerance).IsEqualTo(2e-7);
        foreach (var i in new[] { 1, 3 })
        {
            var face = rounded.GetFace(new(i));
            await Assert.That(face.MassAttribute.HasValue).IsFalse();
            var label = (TorusFaceLabel)face.SurfaceLabel!;
            await Assert.That(label.MajorRadius).IsEqualTo(3d);
            await Assert.That(label.MinorRadius).IsEqualTo(1d);
        }
        var seam = frame.ToWorld(new Point3d(2, 0, 4));
        await Assert.That(rounded.Vertices.ToArray().Any(vertex => vertex.Point.OffsetFrom(seam).Length < 1e-8)).IsTrue();
    }

    /// <summary>Checks the small regular bore just before the rim tubes reach the axis.</summary>
    [Test]
    public async Task Should_keep_the_bore_open_just_short_of_its_radius()
    {
        var result = BrepOperations.OffsetSolidWithRoundedEdges(CreateBore(Frame3d.Identity), 2.9);
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var rounded = BrepConverter.ToKernel(result, validateTopology: true);

        await Assert.That(rounded.IsManifoldSolid).IsTrue();
        var bore = (CylinderFaceLabel)rounded.GetFace(new(2)).SurfaceLabel!;
        await Assert.That(bore.Radius).IsEqualTo(.1).Within(1e-12);
        await Assert.That(rounded.GetFaceArea(new(2), 1e-8)).IsEqualTo(4 * Math.PI * .1 * 4).Within(1e-6);
    }

    /// <summary>Checks the managed refusal once the topology-preserving bore closes.</summary>
    [Test]
    [Arguments(3d)]
    [Arguments(3.5)]
    public async Task Should_refuse_a_bore_that_reaches_the_axis(double distance) =>
        await Assert.That(() => BrepOperations.OffsetSolidWithRoundedEdges(CreateBore(Frame3d.Identity), distance))
            .Throws<NotSupportedException>();

    /// <summary>Verifies that the archived drafted-bore input is outside the canonical two-face admission.</summary>
    [Test]
    public async Task Should_refuse_the_archived_spherical_bored_slab()
    {
        // This archived stock has spherical bore transitions and planar faces. It is an independent control input.
        var (raw, _) = await SolidCoreReference.ReadRecord("draft_spherical_bore", "TEDTOOLKIT_DRAFT_SPHERICAL_BORE_REFERENCE", "full-input");
        var record = BrepConverter.FromSolidCoreRecord(raw);
        await Assert.That(record.Faces.Length).IsEqualTo(7);
        await Assert.That(() => BrepOperations.OffsetSolidWithRoundedEdges(record, 1)).Throws<NotSupportedException>();
    }

    /// <summary>Verifies that canonical admission checks the interior of the sphere chart as well as its intact boundary.</summary>
    [Test]
    public async Task Should_refuse_a_spherical_bore_with_a_distorted_interior_control()
    {
        var source = CreateBore(Frame3d.Identity);
        var face = source.Faces.Single(item => item.SurfaceLabel is SphereSurfaceRecord);
        var faceIndex = source.Faces.IndexOf(face);
        var spline = face.Surface!;
        var countV = spline.KnotsV.Length - spline.DegreeV - 1;
        // On the clamped chart this control is interior in both directions, so all four boundary curves stay intact.
        var interiorIndex = countV + 1;
        var original = spline.Controls[interiorIndex];
        var changed = spline with { Controls = spline.Controls.SetItem(interiorIndex, original with { X = original.X + .01 }) };
        var distorted = source with { Faces = source.Faces.SetItem(faceIndex, face with { Surface = changed }) };
        distorted.ValidateTopology(requireMatchingTrimParameters: true);

        await Assert.That(() => BrepOperations.OffsetSolidWithRoundedEdges(distorted, 1)).Throws<NotSupportedException>();
    }

    private static BrepRecord CreateBore(Frame3d placement)
    {
        if (!Frame3d.TryCreate(default, new(1, 0, 0), new(0, 0, 1), out var meridian))
            throw new InvalidOperationException("The fixture meridian frame is invalid.");
        var latitude = Math.Atan2(4, 3);
        var arc = new CircularArc3d(new Circle3d(meridian, 5), -latitude, latitude).ToBSplineCurve();
        var line = new LineSegment3d(new(3, 0, 4), new(3, 0, -4)).ToBSplineCurve();
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateRotationalSweep([arc, line], default, new(0, 0, 1), 360));
        var frame = new FrameRecord(default, new(1, 0, 0), new(0, 1, 0));
        var faces = source.Faces.Select(face => face.Surface!.DegreeV == 1
            ? face with { SurfaceLabel = new CylinderSurfaceRecord(frame, 3), MassAttribute = new(2, .2) }
            : face with { SurfaceLabel = new SphereSurfaceRecord(frame, 5), MassAttribute = new(1, .1) });
        var body = BrepConverter.ToKernel(source with { Faces = [.. faces] }, validateTopology: true)
            .Transform(Transform3d.FromFrame(placement));
        var placed = BrepConverter.ToRecord(body);
        return placed with
        {
            Tolerance = 2e-6,
            Faces = [.. placed.Faces.Select(face => face with
            {
                Tolerance = face.SurfaceLabel is CylinderSurfaceRecord ? 2e-7 : 1e-7,
            })],
        };
    }
}
