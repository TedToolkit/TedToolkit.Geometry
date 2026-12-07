using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class HollowCylinderTests
{
    /// <summary>Compares a hollow cylinder after record exchange, measurement, and meshing with both pinned kernels.</summary>
    [Test]
    public async Task Should_round_trip_measure_and_tessellate_a_hollow_cylinder()
    {
        const double height = 4;
        const double innerRadius = 1.5;
        const double outerRadius = 3.5;
        var area = 2 * Math.PI * (outerRadius + innerRadius) * height +
            2 * Math.PI * (outerRadius * outerRadius - innerRadius * innerRadius);
        var volume = Math.PI * (outerRadius * outerRadius - innerRadius * innerRadius) * height;

        var source = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, height, innerRadius, outerRadius, 0, 360);
        var record = BrepConverter.ToRecord(source);
        var cylinders = record.Faces.Select(face => face.SurfaceLabel).OfType<CylinderSurfaceRecord>()
            .Select(label => label.Radius).Order().ToArray();
        await Assert.That(cylinders.AsSpan().SequenceEqual([innerRadius, outerRadius])).IsTrue();
        var rims = record.Edges.Select(edge => edge.CurveLabel).OfType<CircleRecord>().Select(label => label.Radius).Order().ToArray();
        await Assert.That(rims.AsSpan().SequenceEqual([innerRadius, innerRadius, outerRadius, outerRadius])).IsTrue();
        await Assert.That(record.Shells.Length).IsEqualTo(1);
        var shellUses = record.Regions.Select(region => region.Shells.Single()).ToArray();
        await Assert.That(shellUses[0].Shell).IsEqualTo(shellUses[1].Shell);
        await Assert.That(shellUses[0].IsReversed).IsNotEqualTo(shellUses[1].IsReversed);
        await Assert.That(record.Faces.Count(face => face.Loops.Length == 2)).IsEqualTo(2);

        var serialized = JsonSerializer.Serialize(record);
        var restored = JsonSerializer.Deserialize<BrepRecord>(serialized)!;
        var roundTrip = BrepConverter.ToKernel(restored, validateTopology: true);
        await Assert.That(roundTrip.Faces.ToArray().Count(face => face.SurfaceLabel is CylinderFaceLabel)).IsEqualTo(2);
        await Assert.That(roundTrip.Edges.ToArray().Count(edge => edge.CurveLabel is Circle3d && edge.Curve is BSplineCurve)).IsEqualTo(4);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(roundTrip))).IsEqualTo(serialized);
        await Assert.That(roundTrip.IsManifoldSolid).IsTrue();
        var measured = BrepOperations.Measure(restored);
        await Assert.That(measured.SolidCount).IsEqualTo(1);
        await Assert.That(measured.VoidCount).IsEqualTo(0);
        await Compare(measured.SurfaceArea, area, 1e-6, "analytic B-rep area");
        await Compare(measured.Volume, volume, 1e-6, "analytic B-rep volume");

        var mesh = BrepTessellator.Tessellate(restored);
        await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(restored.Edges.Length);
        await Assert.That(mesh.EdgeVertices.All(indices => indices.Length >= 2)).IsTrue();
        await Assert.That(mesh.Triangles.Select(triangle => triangle.Face).Distinct().Count()).IsEqualTo(restored.Faces.Length);
        var observed = MeasureMesh(mesh);
        await Assert.That(observed.OpenEdges).IsEqualTo(0);
        await Assert.That(observed.InvalidEdges).IsEqualTo(0);
        await Assert.That(observed.Euler).IsEqualTo(0);
        await Compare(observed.Area, area, .005, "analytic mesh area");
        await Compare(observed.Volume, volume, .005, "analytic mesh volume");

        var solidcore = await SolidCoreReference.ReadObservations("hollow_cylinder",
            "TEDTOOLKIT_HOLLOW_CYLINDER_SOLIDCORE_REFERENCE");
        await Assert.That(solidcore["primitive"].Single()).IsEqualTo(0d)
            .Because("The pinned direct primitive is refused; the SolidCore measurements use its annulus extrusion.");
        await CompareReference(solidcore, "SolidCore");

        async Task CompareReference(IReadOnlyDictionary<string, double[]> reference, string name)
        {
            var body = reference["body"];
            double[] counts = [restored.Vertices.Length, restored.Edges.Length, restored.Faces.Length, restored.Regions.Length];
            await Assert.That(body[..4].SequenceEqual(counts)).IsTrue().Because($"{name} B-rep topology");
            await Compare(measured.SurfaceArea, body[4], 4e-6, $"{name} B-rep area");
            await Compare(measured.Volume, body[5], 4e-6, $"{name} B-rep volume");
            var tessellation = reference["mesh"];
            await Assert.That(tessellation[0]).IsGreaterThan(0).Because($"{name} mesh vertices");
            await Assert.That(tessellation[1]).IsGreaterThan(0).Because($"{name} mesh triangles");
            await Assert.That(tessellation[2..5].SequenceEqual([observed.OpenEdges, observed.InvalidEdges, observed.Euler]))
                .IsTrue().Because($"{name} closed, consistently wound annular solid");
            await Compare(observed.Area, tessellation[5], .005, $"{name} mesh area");
            await Compare(observed.Volume, tessellation[6], .005, $"{name} mesh volume");
        }
    }

    internal static MeshObservation MeasureMesh(BrepMesh mesh)
    {
        var uses = new Dictionary<(int Low, int High), (int Count, int Orientation)>();
        var area = 0d;
        var volume = 0d;
        foreach (var triangle in mesh.Triangles)
        {
            var a = mesh.Vertices[triangle.A];
            var b = mesh.Vertices[triangle.B];
            var c = mesh.Vertices[triangle.C];
            var normal = Cross(Subtract(b, a), Subtract(c, a));
            area += Math.Sqrt(Dot(normal, normal)) / 2;
            volume += Dot(a, Cross(b, c)) / 6;
            AddUse(triangle.A, triangle.B);
            AddUse(triangle.B, triangle.C);
            AddUse(triangle.C, triangle.A);
        }
        return new(uses.Values.Count(use => use.Count == 1),
            uses.Values.Count(use => use.Count > 2 || use.Count == 2 && use.Orientation != 0),
            mesh.Vertices.Length - uses.Count + mesh.Triangles.Length, area, volume);

        void AddUse(int from, int to)
        {
            var key = (Math.Min(from, to), Math.Max(from, to));
            uses.TryGetValue(key, out var previous);
            uses[key] = (previous.Count + 1, previous.Orientation + (from < to ? 1 : -1));
        }
    }

    private static Coordinate3 Subtract(Coordinate3 first, Coordinate3 second) =>
        new(first.X - second.X, first.Y - second.Y, first.Z - second.Z);

    private static Coordinate3 Cross(Coordinate3 a, Coordinate3 b) =>
        new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);

    private static double Dot(Coordinate3 a, Coordinate3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

    private static async Task Compare(double actual, double expected, double relativeTolerance, string key) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(Math.Abs(expected) * relativeTolerance).Because(key);

    internal readonly record struct MeshObservation(int OpenEdges, int InvalidEdges, int Euler, double Area, double Volume);
}
