using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class NativeObliqueClevisStepMeshTests
{
    /// <summary>Meshes both clevis boundaries completely and keeps display facet centroids within the requested chord band.</summary>
    [Test]
    public async Task Should_mesh_the_oblique_clevis_after_a_step_round_trip()
    {
        // SolidCraft #18783, crates/kernel/src/display_plan_tests.rs.
        var x = new Vector3d(.657964, .376525, .65216);
        var y = new Vector3d(-.753049, .328982, .569814);
        var stock = ExtrudeRectangle(new(120, -5973.590675, 323.515737), x, y, new(-22, -22), new(82, 22), 42);
        var slot = ExtrudeRectangle(new(120, -5984.415993, 329.765737), x, y, new(-23, -23), new(32, 23), 17);
        var crossHole = Cylinder(new(120, -5972.72465, 323.015737), new(0, -.866025, .5), 8.5, 44);
        var bore = Cylinder(new(174.611031, -5960.525667, 388.144994), x.Scale(-1), 8, 22);
        var body = Brep.Boolean(stock, slot, BrepBooleanOperation.Difference);
        body = Brep.Boolean(body, crossHole, BrepBooleanOperation.Difference);
        body = Brep.Boolean(body, bore, BrepBooleanOperation.Difference);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var original = BrepConverter.ToRecordWithRadialUses(body);
        original.ValidateTopology(requireMatchingTrimParameters: true);

        var step = StepPartWriter.Write([new(original, "Oblique Clevis")], partName: "Oblique Clevis");
        var imported = StepGeometryReader.ReadSolids(StepPart21.Parse(step.Text));
        await Assert.That(imported.Failures.Length).IsEqualTo(0);
        await Assert.That(imported.Bodies.Length).IsEqualTo(1);
        var reopened = imported.Bodies.Single().Record;
        reopened.ValidateTopology(requireMatchingTrimParameters: true);

        foreach (var (label, record) in new[] { ("constructed clevis", original), ("STEP clevis", reopened) })
        {
            var points = record.Vertices.Select(vertex => vertex.Point).ToArray();
            var size = new Vector3d(points.Max(point => point.X) - points.Min(point => point.X),
                points.Max(point => point.Y) - points.Min(point => point.Y),
                points.Max(point => point.Z) - points.Min(point => point.Z)).Length;
            var chord = MeshTolerance.ForExportSize(size).Chord;
            var display = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(chord)
            {
                UseFaceSizing = true,
                UseStructuredFaceGrids = true,
                IncludeCornerNormals = true,
            });
            await AssertClosedOutward(display, record.Faces.Length, $"{label} display mesh");
            await AssertDisplayCentroids(record, display, chord, label);
            var quality = BrepTessellator.PrepareQualityMesh(record, new BrepMeshSpecification(chord), size).Evaluate();
            await Assert.That(quality.LenientFaces.Length).IsEqualTo(0).Because(label);
            await AssertClosedOutward(quality, record.Faces.Length, $"{label} quality export");
        }
    }

    private static async Task AssertDisplayCentroids(BrepRecord record, BrepMesh display, double chord, string label)
    {
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        foreach (var triangles in display.Triangles.GroupBy(triangle => triangle.Face))
        {
            var face = body.GetFace(new(triangles.Key));
            var projector = new SurfaceProjector((ISurface3d?)face.Plane ?? face.Surface);
            // Allow a 5% margin for the numerical closest-point query on imported spline supports.
            var outsideChord = triangles.Count(triangle =>
            {
                var a = display.Vertices[triangle.A];
                var b = display.Vertices[triangle.B];
                var c = display.Vertices[triangle.C];
                var centroid = new Point3d((a.X + b.X + c.X) / 3, (a.Y + b.Y + c.Y) / 3, (a.Z + b.Z + c.Z) / 3);
                return !projector.TryProject(centroid, out _, 1.05 * chord);
            });
            await Assert.That(outsideChord).IsEqualTo(0).Because($"{label} display facet centroids on F{triangles.Key}");
        }
    }

    private static async Task AssertClosedOutward(BrepMesh mesh, int faceCount, string label)
    {
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(0).Because(label);
        await Assert.That(mesh.GetFacesWithTriangles(faceCount).All(covered => covered)).IsTrue().Because(label);
        await Assert.That(mesh.UnmeshedFaces.Length).IsEqualTo(0).Because(label);
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length).Because(label);

        // Native watertightness uses exact welded positions, including coincident chart seam copies.
        var positions = new Dictionary<Coordinate3, int>();
        var welded = mesh.Vertices.Select(point =>
        {
            if (!positions.TryGetValue(point, out var index))
                positions.Add(point, index = positions.Count);
            return index;
        }).ToArray();
        var sides = new Dictionary<(int A, int B), (int Count, int Balance)>();
        var oriented = 0;
        foreach (var (triangle, normals) in mesh.Triangles.Zip(mesh.CornerNormals))
        {
            AddSide(welded[triangle.A], welded[triangle.B]);
            AddSide(welded[triangle.B], welded[triangle.C]);
            AddSide(welded[triangle.C], welded[triangle.A]);
            if (normals is not { A: { } a, B: { } b, C: { } c } || !mesh.TryGetTriangleVertices(triangle, out var vertices))
                continue;
            var cross = Position(vertices.B).OffsetFrom(Position(vertices.A)).Cross(Position(vertices.C).OffsetFrom(Position(vertices.A)));
            if (cross.Dot(a.Add(b).Add(c)) > 0)
                oriented++;
        }
        await Assert.That(sides.Values.All(side => side == (2, 0))).IsTrue().Because(label);
        await Assert.That(oriented).IsEqualTo(mesh.Triangles.Length).Because(label);
        await Assert.That(mesh.GetSignedVolume()).IsGreaterThan(0).Because(label);

        void AddSide(int a, int b)
        {
            var key = a < b ? (a, b) : (b, a);
            var side = sides.GetValueOrDefault(key);
            sides[key] = (side.Count + 1, side.Balance + (a < b ? 1 : -1));
        }

        static Point3d Position(Coordinate3 point) => new(point.X, point.Y, point.Z);
    }

    private static Brep ExtrudeRectangle(Point3d origin, Vector3d x, Vector3d y, Point2d lo, Point2d hi, double depth)
    {
        var u = Unit(x);
        var v = Unit(Unit(u.Cross(y)).Cross(u));
        var a = OnPlane(lo.X, lo.Y);
        var b = OnPlane(hi.X, lo.Y);
        var c = OnPlane(hi.X, hi.Y);
        var d = OnPlane(lo.X, hi.Y);
        return BrepPrimitives.CreateExtrusion(
            [new LineSegment3d(a, b), new LineSegment3d(b, c), new LineSegment3d(c, d), new LineSegment3d(d, a)], u.Cross(v), depth);

        Point3d OnPlane(double s, double t) => origin.Along(u, s).Along(v, t);
    }

    private static Brep Cylinder(Point3d origin, Vector3d axis, double radius, double height)
    {
        // Match PlaneGeom::from_normal and the native cylinder_plan seam.
        const double seam = .6131;
        var n = Unit(axis);
        var seed = Math.Abs(n.Z) > .9 ? new Vector3d(1, 0, 0) : new Vector3d(0, 0, 1).Cross(n);
        var u = Unit(seed.Subtract(n.Scale(seed.Dot(n))));
        var v = Unit(n.Cross(u));
        var radial = u.Scale(Math.Cos(seam)).Add(v.Scale(Math.Sin(seam)));
        if (!Frame3d.TryCreateFromStep(origin, n, radial, out var frame))
            throw new InvalidOperationException("Cannot reproduce the native cutter frame.");
        return BrepPrimitives.CreateCylinder(frame, radius, height);
    }

    private static Vector3d Unit(Vector3d vector) => vector.Scale(1 / Math.Sqrt(vector.LengthSquared));
}
