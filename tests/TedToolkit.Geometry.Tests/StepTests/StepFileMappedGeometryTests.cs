using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepFileMappedGeometryTests
{
    [Test]
    public async Task File_mapping_resolves_vertices_and_bounds_edges_in_authored_order()
    {
        var mapped = ReadFile();
        var native = await ReadNative();
        await Compare(mapped.Bodies.Select(body => (double)body.Topology.Id).ToArray(), native["spatial-bodies"], "read bodies");
        await Compare(mapped.Failures.Select(body => (double)body.Id).ToArray(), native["spatial-failures"], "failed bodies");
        var body = mapped.Bodies.Single();
        var vertices = new List<double>();
        foreach (var vertex in body.Topology.Vertices)
            vertices.AddRange([vertex.Id, .. Coordinates(body.Vertices[vertex.Id])]);
        await Compare(vertices, native["spatial-vertices"], "vertices in millimeters");

        var edges = new List<double>();
        foreach (var source in body.Topology.Edges)
        {
            var edge = body.Edges[source.Id];
            edges.AddRange([source.Id, source.StartVertexId, source.EndVertexId,
                edge.SameSense ? 1 : 0, edge.StartParameter, edge.EndParameter]);
            AddCurve(edges, edge.Curve);
        }
        await Compare(edges, native["spatial-edges"], "edge branches and directed intervals");
        var forwardSeam = body.Edges[41];
        await Assert.That(forwardSeam.EndParameter).IsGreaterThan(Math.PI);
        var fullTurn = body.Edges[42];
        await Assert.That(fullTurn.SameSense).IsFalse();
        await Assert.That(fullTurn.StartParameter - fullTurn.EndParameter).IsEqualTo(Math.Tau).Within(1e-14);
        await Assert.That(body.Edges[40].StartParameter).IsGreaterThan(body.Edges[40].EndParameter);

        var rational = body.Edges[44];
        await Assert.That(rational.StartParameter).IsEqualTo(.25).Within(1e-10);
        await Assert.That(rational.EndParameter).IsEqualTo(.75).Within(1e-10);
        await Compare(Coordinates(rational.Curve.Evaluate(.37)), native["spatial-rational-sample"], "rational curve sample");
        await Assert.That(mapped.Source.Bodies.Length).IsEqualTo(3);
        await Assert.That(mapped.Failures.All(failure => failure.Reason.Length > 0)).IsTrue();
    }

    [Test]
    public async Task File_mapping_resolves_surface_frames_sweep_profiles_and_shared_polygon_edges()
    {
        var body = ReadFile().Bodies.Single();
        var native = await ReadNative();
        var surfaces = new List<double>();
        foreach (var source in body.Topology.Faces)
        {
            surfaces.Add(source.Id);
            AddSurface(surfaces, body.FaceSurfaces[source.Id]);
        }
        await Compare(surfaces, native["spatial-faces"], "face definitions");
        var polygons = new List<double>();
        foreach (var edge in body.PolygonEdges)
        {
            polygons.AddRange([edge.StartPointId, edge.EndPointId]);
            AddCurve(polygons, edge.Curve);
        }
        await Compare(polygons, native["spatial-polygon-edges"], "shared polygon edges");

        var plane = (PlanarSurface3d)body.FaceSurfaces[50];
        await Assert.That(plane.AxisU).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(plane.AxisV).IsEqualTo(new Vector3d(0, -1, 0));
        var polygonPlane = (PlanarSurface3d)body.FaceSurfaces[68];
        await Assert.That(polygonPlane.AxisU).IsEqualTo(new Vector3d(1, 0, 0));
        await Assert.That(body.PolygonEdges.Length).IsEqualTo(4);

        var extrusion = (LinearExtrusionSurface3d)body.FaceSurfaces[75];
        var jet = extrusion.EvaluateWithDerivatives(.5, .75);
        await Assert.That(jet.DerivativeV).IsEqualTo(new Vector3d(0, 0, 15));
    }

    private static void AddSurface(List<double> values, ISurface3d surface)
    {
        switch (surface)
        {
            case PlanarSurface3d plane:
                values.AddRange([0, .. Coordinates(plane.Origin), .. Coordinates(plane.AxisU), .. Coordinates(plane.AxisV)]);
                break;
            case CylinderSurface3d cylinder:
                values.AddRange([1, cylinder.Radius, .. Frame(cylinder.Frame)]);
                break;
            case ConeSurface3d cone:
                values.AddRange([2, cone.RadiusAtOrigin, cone.HalfAngleRadians, .. Frame(cone.Frame)]);
                break;
            case SphereSurface3d sphere:
                values.AddRange([3, sphere.Radius, .. Frame(sphere.Frame)]);
                break;
            case TorusSurface3d torus:
                values.AddRange([4, torus.MajorRadius, torus.MinorRadius, .. Frame(torus.Frame)]);
                break;
            case PlacedRevolutionSurface3d revolution:
                values.AddRange([5, .. Coordinates(revolution.AxisOrigin), .. Coordinates(revolution.AxisDirection)]);
                AddCurve(values, revolution.Profile);
                break;
            case LinearExtrusionSurface3d extrusion:
                values.AddRange([6, .. Coordinates(extrusion.TranslationPerUnit)]);
                AddCurve(values, extrusion.Profile);
                break;
            case BSplineSurface spline:
                values.AddRange([7, spline.DegreeU, spline.DegreeV]);
                foreach (var point in spline.ControlPoints)
                    values.AddRange(Coordinates(point));
                values.AddRange(spline.Weights.ToArray());
                break;
            default:
                throw new NotSupportedException(surface.GetType().Name);
        }
    }

    private static void AddCurve(List<double> values, ICurve3d curve)
    {
        switch (curve)
        {
            case Line3d line:
                values.AddRange([0, .. Coordinates(line.Origin), .. Coordinates(line.Direction)]);
                break;
            case Circle3d circle:
                values.AddRange([1, circle.Radius, .. Frame(circle.Frame)]);
                break;
            case Ellipse3d ellipse:
                values.AddRange([2, ellipse.XRadius, ellipse.YRadius, .. Frame(ellipse.Frame)]);
                break;
            case BSplineCurve spline:
                values.AddRange([3, spline.Degree, spline.ControlPoints.Length, spline.Knots.Length]);
                foreach (var point in spline.ControlPoints)
                    values.AddRange(Coordinates(point));
                values.AddRange(spline.Knots.ToArray());
                values.AddRange(spline.Weights.ToArray());
                break;
            default:
                throw new NotSupportedException(curve.GetType().Name);
        }
    }

    private static double[] Frame(Frame3d frame) => [.. Coordinates(frame.Origin), .. Coordinates(frame.XAxis), .. Coordinates(frame.YAxis)];
    private static double[] Coordinates(Point3d point) => [point.X, point.Y, point.Z];
    private static double[] Coordinates(Vector3d vector) => [vector.X, vector.Y, vector.Z];

    private static StepMappedFile ReadFile() =>
        StepGeometryReader.ReadFileGeometry(StepPart21.Parse(File.ReadAllText(
            Path.Combine(AppContext.BaseDirectory, "Reference", "step_file_mapped_geometry.stp"))));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("step_file_import", "TEDTOOLKIT_STEP_FILE_IMPORT_REFERENCE");

    private static async Task Compare(IReadOnlyList<double> actual, IReadOnlyList<double> expected, string subject)
    {
        await Assert.That(actual.Count).IsEqualTo(expected.Count).Because(subject);
        for (var i = 0; i < actual.Count; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-10 * Math.Max(Math.Abs(expected[i]), 1))
                .Because($"{subject}, value {i}");
    }
}
