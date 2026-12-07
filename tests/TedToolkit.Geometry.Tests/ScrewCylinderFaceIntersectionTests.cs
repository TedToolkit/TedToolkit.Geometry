using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class ScrewCylinderFaceIntersectionTests
{
    private const double Tolerance = .001;
    private static readonly BrepFaceId WallFace = new(0);

    [Test]
    [Arguments(false, 0.0)]
    [Arguments(true, 0.0)]
    [Arguments(false, 0.4)]
    public async Task Should_return_height_and_seam_clipped_sections_with_both_face_traces(bool reverseOrder, double seamAngle)
    {
        var wall = CreateWall();
        var seam = new Vector3d(Math.Cos(seamAngle), Math.Sin(seamAngle), 0);
        if (!Frame3d.TryCreateFromStep(new(0, 0, 1.4), new(0, 0, 1), seam, out var frame))
            throw new InvalidOperationException("The cylinder fixture has an invalid seam.");
        var cylinder = BrepPrimitives.CreateCylinder(frame, 2.5, 1.9);
        var cylinderId = FindCylinderFace(cylinder);
        var face = cylinder.GetFace(cylinderId);
        var domain = face.Surface.ActiveSurfaceBounds;
        var closedForm = Brep.TryIntersectScrewCylinderFaces(wall.GetFace(WallFace), face, domain, !reverseOrder, Tolerance, default);
        await Assert.That(closedForm).IsNotNull();
        var sectionProofs = closedForm!.Curves.ToArray();
        await Assert.That(sectionProofs.Length).IsEqualTo(2);

        var hit = reverseOrder
            ? cylinder.IntersectBoundary(cylinderId, wall, WallFace, Tolerance)
            : wall.IntersectBoundary(WallFace, cylinder, cylinderId, Tolerance);
        var curves = hit.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo(2);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        var endpoints = new List<Point3d>();
        var seamSides = new List<double>();
        foreach (var section in curves)
        {
            var wallTrim = reverseOrder ? section.SecondParameters : section.FirstParameters;
            var cylinderTrim = reverseOrder ? section.FirstParameters : section.SecondParameters;
            for (var i = 0; i <= 8; i++)
            {
                var station = section.Interval.Evaluate(i / 8d);
                var side = i == 8 ? SplineKnotSide.Left : SplineKnotSide.Right;
                var p = section.Curve.Evaluate(station, side);
                var uv = wallTrim.Evaluate(station, side);
                var st = cylinderTrim.Evaluate(station, side);
                var (w, wu, wv) = wall.GetFace(WallFace).Surface.EvaluateWithDerivatives(uv.X, uv.Y);
                var (c, cu, cv) = face.Surface.EvaluateWithDerivatives(st.X, st.Y);
                await Assert.That(w.OffsetFrom(p).Length).IsLessThan(1e-11);
                await Assert.That(c.OffsetFrom(p).Length).IsLessThan(Tolerance / 4);
                await Assert.That(double.Hypot(p.X, p.Y)).IsEqualTo(2.5).Within(1e-10);
                if (i == 4)
                {
                    var tangent = section.Curve.EvaluateJet(station, side).FirstDerivative;
                    var direction = wu.Cross(wv).Cross(cu.Cross(cv)).Dot(tangent);
                    await Assert.That(reverseOrder ? -direction : direction).IsGreaterThan(0);
                }
                if (i is 0 or 8)
                {
                    endpoints.Add(p);
                    var radial = new Vector3d(p.X, p.Y, 0);
                    if (radial.Cross(seam).Length < 1e-8 && radial.Dot(seam) > 0)
                        seamSides.Add(st.X);
                }
            }
        }
        await Assert.That(endpoints.Min(p => p.Z)).IsEqualTo(1.4).Within(1e-10);
        await Assert.That(endpoints.Max(p => p.Z)).IsEqualTo(3.3).Within(1e-10);
        await Assert.That(seamSides.Count).IsEqualTo(2);
        await Assert.That(seamSides.Min()).IsEqualTo(domain.U.Min).Within(1e-9);
        await Assert.That(seamSides.Max()).IsEqualTo(domain.U.Max).Within(1e-9);
    }

    [Test]
    public async Task Should_defer_to_the_general_intersection_for_partial_turns_and_offset_axes()
    {
        var wall = CreateWall().GetFace(WallFace);
        var frame = Frame3d.Identity.Translate(new(0, 0, 1.4));
        var whole = BrepPrimitives.CreateCylinder(frame, 2.5, 1.9);
        var fullFace = whole.GetFace(FindCylinderFace(whole));
        var full = fullFace.Surface.ActiveSurfaceBounds;
        var partial = new BrepFace(fullFace.Surface, [], false, modeledDomain: new(full.Min.X, full.Min.Y, full.U.Midpoint, full.Max.Y),
            surfaceLabel: fullFace.SurfaceLabel);
        var shifted = BrepPrimitives.CreateCylinder(frame.Translate(new(.01, 0, 0)), 2.5, 1.9);
        foreach (var face in new[] { partial, shifted.GetFace(FindCylinderFace(shifted)) })
            await Assert.That(Brep.TryIntersectScrewCylinderFaces(wall, face, face.Surface.ActiveSurfaceBounds,
                true, Tolerance, default)).IsNull();
    }

    [Test]
    public async Task Should_cut_the_section_at_an_authored_screw_wall_hole_after_record_exchange()
    {
        var wall = CreateWall(withHole: true);
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(0, 0, 1.4)), 2.5, 1.9);
        var cylinderId = FindCylinderFace(cylinder);
        var hit = BrepOperations.IntersectBoundary(BrepConverter.ToRecord(wall), WallFace, BrepConverter.ToRecord(cylinder),
            cylinderId, Tolerance);
        var curves = hit.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo(3);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        var ends = new List<double>();
        foreach (var section in curves)
        {
            var trim = section.FirstParameters;
            var start = trim.Evaluate(section.Interval.Min).X;
            var end = trim.Evaluate(section.Interval.Max, SplineKnotSide.Left).X;
            await Assert.That(Math.Max(start, end) <= 3.5 + 1e-8 || Math.Min(start, end) >= 4.5 - 1e-8).IsTrue();
            ends.Add(start);
            ends.Add(end);
        }
        await Assert.That(ends.Min(station => Math.Abs(station - 3.5))).IsLessThan(1e-8);
        await Assert.That(ends.Min(station => Math.Abs(station - 4.5))).IsLessThan(1e-8);
    }

    private static Brep CreateWall(bool withHole = false)
    {
        var profile = new BSplineCurve(1, [new(2, 0, 0), new(3, 0, .5)], [0, 0, 1, 1]);
        var definition = new ScrewSweepSurface3d(profile, default, new(0, 0, 1), 2.8, new(0, 1.3 * Math.Tau));
        if (!definition.TryCreateNurbsForm(.0005, out var form))
            throw new InvalidOperationException("The screw wall fixture could not be represented.");
        var surface = form.NurbsForm;
        var sheet = BrepPrimitives.CreateSurfaceSheet(surface);
        var vertices = sheet.Vertices.ToArray().ToList();
        var edges = sheet.Edges.ToArray().ToList();
        var loops = sheet.Loops.ToArray().ToList();
        if (withHole)
        {
            Point2d[] corners = [new(3.5, .3), new(3.5, .7), new(4.5, .7), new(4.5, .3)];
            var trims = new BrepTrim[corners.Length];
            var firstVertex = vertices.Count;
            for (var i = 0; i < corners.Length; i++)
            {
                var next = (i + 1) % corners.Length;
                var (a, b) = (corners[i], corners[next]);
                var alongU = a.Y == b.Y;
                var range = alongU ? new ParameterInterval(a.X, b.X) : new(a.Y, b.Y);
                var edge = alongU ? surface.CreateIsoCurveAtV(a.Y, range) : surface.CreateIsoCurveAtU(a.X, range);
                if (alongU ? a.X > b.X : a.Y > b.Y)
                    edge = edge.Reverse();
                var uv = new BSplineCurve2d(1, [a, b], [range.Min, range.Min, range.Max, range.Max]);
                trims[i] = new(new BrepEdgeId(edges.Count), null, false, uv);
                edges.Add(new(edge, range, new(firstVertex + i), new(firstVertex + next)));
                vertices.Add(new(surface.Evaluate(a.X, a.Y)));
            }
            loops.Add(new(trims));
        }

        var face = new BrepFace(surface, Enumerable.Range(0, loops.Count).Select(i => new BrepLoopId(i)).ToArray())
            .WithScrewSweepDefinition(new(form));
        return new(vertices.ToArray(), edges.ToArray(), loops.ToArray(), [face], sheet.Shells.ToArray(),
            sheet.Regions.ToArray(), sheet.Tolerance);
    }

    private static BrepFaceId FindCylinderFace(Brep body) =>
        new(Array.FindIndex(body.Faces.ToArray(), face => face.SurfaceLabel is CylinderFaceLabel));
}
