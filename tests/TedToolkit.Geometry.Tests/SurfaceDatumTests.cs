// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceDatumTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly AnalyticSurfaceDefinition.Plane Plane = new(new(0, 0, 2), new(0, 0, 2));
    private static readonly AnalyticSurfaceDefinition.Cylinder Cylinder = new(new(60, 0, 0), new(0, 0, 3), 5);
    private static readonly AnalyticSurfaceDefinition.Sphere Sphere = new(new(0, 0, 60), 5);
    private static readonly AnalyticSurfaceDefinition.Cone Cone = new(default, new(0, 0, 2), Math.PI / 4);
    private static readonly AnalyticSurfaceDefinition.Torus Torus = new(default, new(0, 0, 2), 10, 2);

    [Test]
    public async Task Should_match_analytic_normal_feet_and_degenerate_radial_directions()
    {
        foreach (var (key, support, point) in new (string, AnalyticSurfaceDefinition, Point3d)[]
        {
            ("foot-plane", Plane, new(3, 4, 7)),
            ("foot-cylinder", Cylinder, new(66, 8, 5)),
            ("foot-cylinder-axis", Cylinder, new(60, 0, 5)),
            ("foot-cylinder-at-zone", new AnalyticSurfaceDefinition.Cylinder(default, Z, 5), new(1e-5, 0, 5)),
            ("foot-sphere", Sphere, new(0, 3, 64)),
            ("foot-sphere-center", Sphere, new(0, 0, 60)),
            ("foot-cone", Cone, new(3, 0, 2)),
            ("foot-cone-behind", Cone, new(1, 0, -3)),
            ("foot-cone-axis", Cone, new(0, 0, -3)),
            ("foot-torus-outer", Torus, new(15, 0, 0)),
            ("foot-torus-inner", Torus, new(8.5, 0, 0)),
            ("foot-torus-tube-center", Torus, new(10, 0, 0)),
            ("foot-torus-axis", Torus, new(0, 0, 1)),
            ("foot-nonfinite", Plane, new(0, double.NaN, 0)),
        })
            await Compare(key, () => Read(DatumSurfaceQueries.GetFootAndNormal(support, point)));
        var pointOutside = new Point3d(3, 0, 2);
        var foot = DatumSurfaceQueries.GetFootAndNormal(Cone, pointOutside);
        await Assert.That(foot.Normal.Length).IsEqualTo(1).Within(1e-12);
        await Assert.That(pointOutside.OffsetFrom(foot.Point).Cross(foot.Normal).Length).IsLessThan(1e-12);
        await Assert.That(foot.Point.X).IsEqualTo(foot.Point.Z).Within(1e-12);
    }

    [Test]
    public async Task Should_match_facing_directions_with_turns_side_selection_and_apex_limits()
    {
        foreach (var (key, support, at, towards, angle) in new (string, AnalyticSurfaceDefinition, Point3d, Vector3d, double)[]
        {
            ("facing-plane", Plane, new(3, 4, 7), default, 0),
            ("facing-cylinder", Cylinder, new(60, 5, 7), X, Math.PI / 2),
            ("facing-cylinder-far-side", Cylinder, new(60, -5, 7), X, Math.PI / 2),
            ("facing-cylinder-oblique", Cylinder, new(66, 8, 5), new(1, 0, 2), .3),
            ("facing-reference-along", Cylinder, new(66, 8, 5), Z, 0),
            ("facing-reference-near-axis", Cylinder, new(66, 8, 5), new(1e-9, 0, 1), 0),
            ("facing-reference-zero", Cylinder, new(66, 8, 5), default, 0),
            ("facing-cone", Cone, new(2, 0, 3), X, .4),
            ("facing-cone-apex", Cone, new(1, 0, 0), X, 0),
            ("facing-torus-equator", Torus, new(3, 4, 8), X, Math.PI / 2),
            ("facing-sphere", Sphere, new(0, -1, 60), Y, 0),
            ("facing-sphere-turn", Sphere, new(0, -1, 60), Y, .1),
            ("facing-invalid-angle", Plane, default, X, double.NaN),
        })
            await Compare(key, () => Read(DatumSurfaceQueries.GetFacingPoint(support, at, towards, angle)));
        var witness = new Point3d(60, -5, 7);
        var facing = DatumSurfaceQueries.GetFacingPoint(Cylinder, witness, X, Math.PI / 2);
        await Assert.That(facing.Z).IsEqualTo(witness.Z);
        await Assert.That(facing.OffsetFrom(new(60, 0, 7)).Length).IsEqualTo(Cylinder.Radius).Within(1e-12);
    }

    [Test]
    public async Task Should_match_normalized_axes_and_analytic_record_definitions()
    {
        await Compare("surface-axis-cylinder", () => Read(DatumSurfaceQueries.GetAxis(Cylinder)));
        await Compare("surface-axis-sphere", () => Read(DatumSurfaceQueries.GetAxis(Sphere)));
        await Compare("surface-center-cylinder", () => Read(DatumSurfaceQueries.GetCenter(Cylinder)));
        await Compare("surface-center-torus", () => Read(DatumSurfaceQueries.GetCenter(Torus)));
        await Compare("normalized-cylinder", () => Read(((AnalyticSurfaceDefinition.Cylinder)DatumSurfaceQueries.Normalize(Cylinder)).Axis));
        await Compare("normalization-zero-axis", () => Read(DatumSurfaceQueries.GetAxis(Cylinder with { Axis = default })));
        await Compare("normalization-negative-radius", () => Read(DatumSurfaceQueries.GetAxis(Cylinder with { Radius = -1 })));

        var body = Labels();
        string[] keys = ["label-plane", "label-plane-points", "label-cylinder", "label-cone", "label-cone-flipped", "label-cone-flat",
            "label-sphere", "label-torus", "label-ball", "label-spline"];
        for (var index = 0; index < keys.Length; index++)
        {
            var face = new BrepFaceId(index);
            await Compare(keys[index], () => Read(DatumOperations.GetFaceAnalytic(body, face)));
        }
        var cone = body.Faces[4].SurfaceLabel!;
        var serialized = JsonSerializer.Serialize(cone);
        var readback = JsonSerializer.Deserialize<SurfaceRecord>(serialized)!;
        var definition = (AnalyticSurfaceDefinition.Cone)SurfaceConverter.ToAnalyticDatum(readback);
        await Assert.That(definition.Axis).IsEqualTo(new Vector3d(0, 0, -1));
        await Assert.That(definition.Apex.Z).IsEqualTo(2).Within(1e-12);
    }

    [Test]
    public async Task Should_match_face_datums_and_vertices_in_record_order()
    {
        var body = Labels();
        await Compare("body-invalid-face", () => Read(DatumOperations.GetFaceAnalytic(body, new(10))));
        await Compare("body-axis-torus", () => Read(DatumOperations.GetFaceAxis(body, new(7))));
        await Compare("body-axis-flat", () => Read(DatumOperations.GetFaceAxis(body, new(0))));
        await Compare("body-axis-spline", () => Read(DatumOperations.GetFaceAxis(body, new(9))));
        await Compare("body-center-ball", () => Read(DatumOperations.GetFaceCenter(body, new(8))));
        await Compare("body-center-flat", () => Read(DatumOperations.GetFaceCenter(body, new(0))));

        var rectangle = BrepPrimitives.CreatePlanarRectangle(default(Frame3d), 2, 3);
        var record = BrepConverter.ToRecord(rectangle);
        var form = (SplineSurfaceRecord)SurfaceConverter.ToRecord(rectangle.GetFace(new(0)).NurbsForm);
        var noLabel = record.Faces[0] with { Surface = form, Plane = null, SurfaceLabel = null };
        var numeric = record with { Faces = [noLabel] };
        var query = new Point3d(4, 1, 5);
        await Compare("body-foot-spline", () => Read(DatumOperations.GetFaceFootAndNormal(numeric, new(0), query)));
        await Compare("body-foot-plane-untrimmed", () => Read(DatumOperations.GetFaceFootAndNormal(body, new(0), query)));
        await Compare("body-normal-cylinder", () => Read(DatumOperations.GetNormalLine(body, new(2), new(66, 8, 5))));
        await Compare("body-tangent-sphere", () =>
        {
            var tangent = DatumOperations.GetTangentPlane(body, new(6), new(0, 3, 64));
            return [.. Read(tangent.Origin), .. Read(tangent.XAxis), .. Read(tangent.ZAxis)];
        });
        await Compare("body-vertex-tie", () => Read(DatumOperations.GetNearestVertex(body, default)));
        await Compare("body-no-vertex", () => Read(DatumOperations.GetNearestVertex(body with { Vertices = [] }, default)));
    }

    private static BrepRecord Labels()
    {
        SurfaceRecord[] labels =
        [
            new PlaneSurfaceRecord(default, new(2, 0, 0), new(1, 3, 0)),
            new PlaneThroughPointsRecord(new(1, 2, 3), new(1, 4, 3), new(1, 2, 6)),
            new CylinderSurfaceRecord(Frame(new(60, 0, 0)), 5),
            new ConeSurfaceRecord(Frame(default), 2, Math.PI / 4),
            new ConeSurfaceRecord(Frame(default), 2, -Math.PI / 4),
            new ConeSurfaceRecord(Frame(default), 2, 0),
            new SphereSurfaceRecord(Frame(new(0, 0, 60)), 5),
            new TorusSurfaceRecord(Frame(new(0, 60, 0)), 10, 2, Math.PI / 3),
            new BallPatchSurfaceRecord(new(3, 2, 1), 4),
            new SplineSurfaceRecord(1, 1, [default, new(0, 3, 0), new(2, 0, 0), new(2, 3, 0)], [0, 0, 2, 2], [0, 0, 3, 3], []),
        ];
        return new(BrepRecord.CurrentVersion, [new(new(1, 0, 0), null), new(new(-1, 0, 0), null)], [], [],
            [.. labels.Select(label => new FaceRecord(null, [], false, null) { SurfaceLabel = label })], [], []);

        static FrameRecord Frame(Coordinate3 origin) => new(origin, new(1, 0, 0), new(0, 1, 0));
    }

    private static double[] Read(Point3d point) => [point.X, point.Y, point.Z];

    private static double[] Read(Vector3d vector) => [vector.X, vector.Y, vector.Z];

    private static double[] Read(Line3d line) => [.. Read(line.Origin), .. Read(line.Direction)];

    private static double[] Read(SurfaceDatum datum) => [.. Read(datum.Point), .. Read(datum.Normal)];

    private static double[] Read((BrepVertexId Vertex, Point3d Point) vertex) => [vertex.Vertex.Index, .. Read(vertex.Point)];

    private static double[] Read(AnalyticSurfaceDefinition support) => support switch
    {
        AnalyticSurfaceDefinition.Plane p => [0, .. Read(p.Point), .. Read(p.Normal)],
        AnalyticSurfaceDefinition.Cylinder c => [1, .. Read(c.Origin), .. Read(c.Axis), c.Radius],
        AnalyticSurfaceDefinition.Cone c => [2, .. Read(c.Apex), .. Read(c.Axis), c.HalfAngleRadians],
        AnalyticSurfaceDefinition.Sphere s => [3, .. Read(s.Center), s.Radius],
        AnalyticSurfaceDefinition.Torus t => [4, .. Read(t.Center), .. Read(t.Axis), t.MajorRadius, t.MinorRadius],
        _ => throw new InvalidOperationException("Unexpected surface."),
    };

    private static async Task Compare(string key, Func<double[]> evaluate)
    {
        double[] actual;
        try
        {
            actual = [1, .. evaluate()];
        }
        catch (DatumConstructionException error)
        {
            var code = error.Reason switch
            {
                DatumFailure.PointOnAxis => -1,
                DatumFailure.BehindApex => -2,
                DatumFailure.ReferenceAlongAxis => -3,
                DatumFailure.NoAxis => -4,
                DatumFailure.NoCenter => -5,
                DatumFailure.NotAnalytic => -6,
                DatumFailure.NoDirection => -7,
                DatumFailure.NoVertex => -8,
                _ => throw new InvalidOperationException("Unexpected datum refusal.", error),
            };
            actual = error.Face is { } face ? [code, face.Index] : [code];
        }
        catch (ArgumentException)
        {
            actual = [-9];
        }
        var reference = await SolidCoreReference.ReadObservations("surface_datums", "TEDTOOLKIT_SURFACE_DATUMS_REFERENCE");
        var expected = reference[key];
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-10).Because($"{key}, value {i}");
    }
}
