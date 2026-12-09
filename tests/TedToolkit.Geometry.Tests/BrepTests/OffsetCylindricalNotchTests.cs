// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Exercises the selected support move used by solidcore-ops/src/blend.rs::offset_face_at.
// The diagonal cylinder is an analytic discriminator, not a saved native output.

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class OffsetCylindricalNotchTests
{
    private const double Radius = 10;
    private const double Distance = 2;
    private const double QueryTolerance = 1e-7;

    /// <summary>Moves either notch plane and rejoins both upper caps to the original circular wall.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_move_one_planar_wall_through_the_original_cylinder(bool transpose)
    {
        var source = CreateNotch(out var cylinder);
        var selectedPoint = Locate(0, 3);
        var stationaryPoint = Locate(3, 0);
        var displacedPoint = Locate(Distance, 3);
        var selected = FindFace(source, selectedPoint);
        var originalVolume = source.GetVolume(1e-8);

        var moved = source.OffsetFaces([selected], Distance);

        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(moved.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(moved.IsManifoldSolid).IsTrue();
        await Assert.That(moved.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(moved.Faces.Length).IsEqualTo(4);
        await Assert.That(FacesAt(moved, displacedPoint).Length).IsEqualTo(1);
        await Assert.That(FacesAt(moved, stationaryPoint).Length).IsEqualTo(1);
        await Assert.That(FacesAt(moved, selectedPoint).Length).IsEqualTo(0);
        await Assert.That(FacesAt(source, selectedPoint).Single()).IsEqualTo(selected);
        await Assert.That(moved.GetFace(FindFace(moved, cylinder.Origin)).Surface.IsPlanar()).IsTrue();

        var wall = moved.Faces.ToArray().Single(face => face.SurfaceLabel is CylinderFaceLabel);
        var label = (CylinderFaceLabel)wall.SurfaceLabel!;
        await Assert.That(label.Radius).IsEqualTo(Radius).Within(QueryTolerance);
        await Assert.That(label.Frame.ZAxis.Cross(cylinder.ZAxis).Length).IsLessThan(QueryTolerance);
        await Assert.That(label.Frame.Origin.OffsetFrom(cylinder.Origin).Cross(cylinder.ZAxis).Length)
            .IsLessThan(QueryTolerance);

        var seams = 0;
        for (var i = 0; i < moved.Edges.Length; i++)
        {
            var uses = moved.GetRadialEdgeUses(new(i)).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            if (uses.Length == 2 && uses[0].Face == uses[1].Face)
            {
                await Assert.That(uses[0].IsUpper).IsNotEqualTo(uses[1].IsUpper);
                seams++;
            }
        }
        await Assert.That(seams).IsEqualTo(1);

        // With u=(x-y)/√2 and h=d/√2 the gained axial interval is 2h for u<0
        // and 2(h-u) for 0<=u<=h. Integrate each against the cylinder's vertical chord.
        var h = Distance / Math.Sqrt(2);
        var square = Radius * Radius - h * h;
        var strip = .5 * (h * Math.Sqrt(square) + Radius * Radius * Math.Asin(h / Radius));
        var moment = (Radius * Radius * Radius - square * Math.Sqrt(square)) / 3;
        var gain = Math.PI * Radius * Radius * h + 4 * (h * strip - moment);
        await Assert.That(moved.GetVolume(1e-8) - originalVolume).IsEqualTo(gain).Within(1e-5);

        Point3d Locate(double x, double y) => transpose ? new(y, x, 0) : new(x, y, 0);
    }

    /// <summary>Joins the oblique and horizontal section endpoints at x=2 within measured roundoff.</summary>
    [Test]
    public async Task Should_validate_independently_evaluated_section_endpoints()
    {
        if (!Frame3d.TryCreate(new(0, 0, 20), new(1, 0, 1), new(0, 1, 0), out var oblique))
            throw new InvalidOperationException("The test plane frame is invalid.");
        var horizontal = Frame3d.Identity.Translate(new(0, 0, 22));

        var body = BrepPrimitives.CreateCylindricalNotchCell(Frame3d.Identity, Radius, oblique, horizontal,
            Brep.DefaultTolerance, Brep.DefaultTolerance, CancellationToken.None);

        await Assert.That(body).IsNotNull();
        var result = body!;
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var vertices = result.Vertices.ToArray();
        var maxVertexTolerance = vertices.Max(vertex => vertex.Tolerance);
        await Assert.That(maxVertexTolerance).IsLessThan(Brep.DefaultTolerance / 2);
        var joints = vertices.Where(vertex => Math.Abs(vertex.Point.X - 2) < QueryTolerance).ToArray();
        await Assert.That(joints.Length).IsEqualTo(2);
        foreach (var joint in joints)
        {
            await Assert.That(joint.Point.Z).IsEqualTo(22).Within(QueryTolerance);
            await Assert.That(Math.Abs(joint.Point.Y)).IsEqualTo(Math.Sqrt(96)).Within(QueryTolerance);
        }
        for (var i = 0; i < result.Faces.Length; i++)
        {
            var loop = result.GetFace(new(i)).Loops[0];
            await Assert.That(result.CheckLoopTrimClosure(new(new(i), false), loop).Length).IsEqualTo(0);
        }
    }

    /// <summary>Leaves an offset with no transverse intersections outside the supported topology.</summary>
    [Test]
    public async Task Should_refuse_a_move_past_both_cylinder_section_roots()
    {
        var body = CreateNotch(out _);
        var selected = FindFace(body, new(0, 3, 0));

        await Assert.That(() => body.OffsetFaces([selected], 30)).Throws<NotSupportedException>();
    }

    /// <summary>Requires the two notch faces to be the only upper boundaries of the cylinder.</summary>
    [Test]
    public async Task Should_refuse_a_notch_that_retains_an_additional_axial_cap()
    {
        var body = CreateNotch(out _, axialLength: 23);
        var selected = FindFace(body, new(0, 3, 0));

        await Assert.That(body.Faces.Length).IsGreaterThan(4);
        await Assert.That(() => body.OffsetFaces([selected], Distance)).Throws<NotSupportedException>();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_intersect_the_chamfer_prism_wall_with_the_moved_plane_in_the_authored_charts(bool transpose)
    {
        var source = CreateNotch(out _);
        var guide = Enumerable.Range(0, source.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = source.GetEdge(id);
            return edge.Curve is LineSegment3d && IsOnGuide(edge.Curve.Evaluate(edge.Interval.Midpoint));
        });
        if (!source.TryPlanBlendRunOut([guide], BrepBlendRunOutKind.Chamfer, [Distance], out var plans) ||
            plans.Single().Section is not BrepBlendRunOutSection.Triangle triangle)
            throw new InvalidOperationException("The chamfer plan is unavailable.");
        var plan = plans.Single();
        var chamfer = BrepPrimitives.CreateProfilePrism(new(new([
            new ProfileLine(default, triangle.FirstContact),
            new ProfileLine(triangle.FirstContact, triangle.SecondContact),
            new ProfileLine(triangle.SecondContact, default),
        ])), plan.Frame, plan.From, plan.To);
        var moved = source.OffsetFaces([FindFace(source, Locate(0, 3))], Distance);
        var wall = FindFace(chamfer, plan.FacePoint);
        var movedPlane = FindFace(moved, Locate(Distance, 3));

        await Assert.That(chamfer.GetFace(wall).Plane).IsNotNull();
        var curves = chamfer.IntersectBoundary(wall, moved, movedPlane, Brep.DefaultTolerance).Curves.ToArray();
        await Assert.That(curves.Length).IsGreaterThan(0);
        var stations = new List<Point3d>();
        foreach (var curve in curves)
        {
            await Assert.That(curve.Curve is LineSegment3d).IsTrue();
            stations.Add(curve.Curve.Evaluate(curve.Interval.Min));
            stations.Add(curve.Curve.Evaluate(curve.Interval.Max));
            var middle = curve.Interval.Midpoint;
            var point = curve.Curve.Evaluate(middle);
            var firstParameters = curve.FirstParameters.Evaluate(middle);
            var secondParameters = curve.SecondParameters.Evaluate(middle);
            var firstLift = chamfer.GetFace(wall).Surface.Evaluate(firstParameters.X, firstParameters.Y);
            var secondLift = moved.GetFace(movedPlane).Surface.Evaluate(secondParameters.X, secondParameters.Y);
            await Assert.That(point.OffsetFrom(firstLift).Length).IsLessThan(QueryTolerance);
            await Assert.That(point.OffsetFrom(secondLift).Length).IsLessThan(QueryTolerance);
        }
        var expected = Locate(Distance, 0);
        foreach (var station in stations)
        {
            await Assert.That(station.X).IsEqualTo(expected.X).Within(QueryTolerance);
            await Assert.That(station.Y).IsEqualTo(expected.Y).Within(QueryTolerance);
        }
        var span = Math.Sqrt(Radius * Radius - Distance * Distance / 2);
        await Assert.That(stations.Min(point => point.Z)).IsEqualTo(-span).Within(1e-5);
        await Assert.That(stations.Max(point => point.Z)).IsEqualTo(span).Within(1e-5);

        static bool IsOnGuide(Point3d point) => double.Hypot(point.X, point.Y) < QueryTolerance && Math.Abs(point.Z) < Radius;
        Point3d Locate(double x, double y) => transpose ? new(y, x, 0) : new(x, y, 0);
    }

    private static Brep CreateNotch(out Frame3d cylinder, double axialLength = 40)
    {
        var diagonal = Math.Sqrt(.5);
        if (!Frame3d.TryCreate(new(-20 * diagonal, -20 * diagonal, 0), new(diagonal, -diagonal, 0),
                new(0, 0, -1), out cylinder))
            throw new InvalidOperationException("The test cylinder frame is invalid.");
        var round = BrepPrimitives.CreateCylinder(cylinder, Radius, axialLength);
        var cutter = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(0, 0, -15)), 40, 40, 30);
        return Brep.Boolean(round, cutter, BrepBooleanOperation.Difference);
    }

    private static BrepFaceId FindFace(Brep body, Point3d point) => FacesAt(body, point).Single();

    private static BrepFaceId[] FacesAt(Brep body, Point3d point) =>
        Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Where(id => body.TryGetFaceParametersAtPoint(id, point, QueryTolerance, out _)).ToArray();
}
