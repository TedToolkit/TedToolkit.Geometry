using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class AngularFaceMergeTests
{
    [Test]
    [Arguments("cylinder-sector", 20d, 150d, 280d, 2d, false, 0d, 0d, false)]
    [Arguments("cylinder-turn", 0d, 180d, 360d, 2d, false, 0d, 0d, false)]
    [Arguments("cone-turn", 0d, 170d, 360d, 3d, false, 0d, 0d, false)]
    [Arguments("cylinder-interior", 20d, 150d, 280d, 2d, true, 0d, 0d, false)]
    [Arguments("cone-interior", 20d, 150d, 280d, 3d, true, 0d, 0d, false)]
    [Arguments("rotated-cylinder-interior", 20d, 150d, 280d, 2d, true, 0d, 90d, false)]
    [Arguments("rotated-cone-interior", 20d, 150d, 280d, 3d, true, 0d, 90d, false)]
    [Arguments("rotated-cylinder-turn", 0d, 180d, 360d, 2d, true, -60d, 120d, false)]
    [Arguments("distinct-cylinders", 20d, 150d, 280d, 2d, true, 0d, 0d, true)]
    public async Task Should_match_angular_sewing_and_merge_on_analytic_faces(string key, double start, double joint,
        double end, double upperRadius, bool fullChart, double firstPhase, double secondPhase, bool tangent)
    {
        var native = await SolidCoreReference.ReadObservations("angular_face_merge", "TEDTOOLKIT_ANGULAR_FACE_MERGE_REFERENCE");
        var angle = joint * (Math.PI / 180);
        var origin = tangent ? new Point3d(-Math.Cos(angle), -Math.Sin(angle), 0) : default;
        var a = Panel(default, 2, upperRadius, start, joint, firstPhase, fullChart);
        var b = Panel(origin, tangent ? 3 : 2, tangent ? 3 : upperRadius, joint, end, secondPhase, fullChart);
        var sewn = BrepOperations.Sew([a, b], 1e-6).Body;
        await Verify(native[key + "-sewn"], sewn);

        var kernel = BrepConverter.ToKernel(sewn);
        var shared = Enumerable.Range(0, kernel.Edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
        {
            var uses = kernel.GetRadialEdgeUses(id);
            return uses.Length == 2 && uses[0].Face != uses[1].Face;
        }).ToArray();
        await Assert.That(shared.Length).IsEqualTo(end - start == 360 ? 2 : 1);
        await Verify(native[key + "-preserved"], BrepOperations.MergeFaces(sewn, shared));

        var result = BrepOperations.MergeFaces(sewn);
        await Verify(native[key + "-merged"], result);
        var height = Math.Sqrt(9 + (upperRadius - 2) * (upperRadius - 2));
        var area = ((upperRadius + 2) / 2 * height * (end - start) + (tangent ? 3 * (end - joint) : 0)) * Math.PI / 180;
        var merged = BrepConverter.ToKernel(result);
        await Assert.That(merged.GetSurfaceArea(1e-8)).IsEqualTo(area).Within(1e-7);
        await Assert.That(ReadTrimGap(merged)).IsLessThan(1e-8);
        for (var i = 0; i < merged.Faces.Length; i++)
            await Assert.That(merged.CheckFaceSeams(new(i))).IsEqualTo(default(BrepFaceSeamCheck));
        if (native.TryGetValue(key + "-seam", out var seam))
        {
            await Assert.That(merged.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            var edge = merged.GetEdge(Enumerable.Range(0, merged.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id => IsSeam(merged, id)));
            var aPoint = merged.GetVertex(edge.StartVertex!.Value).Point;
            var bPoint = merged.GetVertex(edge.EndVertex!.Value).Point;
            var (lower, upper) = aPoint.Z < bPoint.Z ? (aPoint, bPoint) : (bPoint, aPoint);
            await Assert.That(lower.OffsetFrom(new(seam[0], seam[1], seam[2])).Length).IsLessThan(1e-9);
            await Assert.That(upper.OffsetFrom(new(seam[3], seam[4], seam[5])).Length).IsLessThan(1e-9);
        }
    }

    private static BrepRecord Panel(Point3d origin, double low, double high, double from, double to, double phase, bool fullChart)
    {
        var (sin, cos) = Math.SinCos(phase * (Math.PI / 180));
        Frame3d.TryCreate(origin, new(cos, sin, 0), new(-sin, cos, 0), out var frame);
        if (!fullChart)
        {
            var generator = new LineSegment3d(new(low, 0, 0), new(high, 0, 3)).ToBSplineCurve();
            var partial = BSplineSurface.CreateRevolutionSector(generator, Frame3d.Identity, new(from, to))
                .Transform(Transform3d.FromFrame(frame));
            return BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateRectangularSplineSheet(partial, null));
        }

        var support = low == high ? SurfaceOfRevolution3d.CreateCylinder(frame, low, new(0, 3)) :
            SurfaceOfRevolution3d.CreateCone(frame, low, high, 3);
        var domain = new Bounds2d(support.ConvertStepToSpline(from - phase, 0), support.ConvertStepToSpline(to - phase, 3));
        var form = support.ToBSplineSurface();
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(form.Extract(domain), null);
        var face = new BrepFace(form, sheet.Faces[0].Loops.ToArray(), sheet.Faces[0].FirstSideIsReversed, modeledDomain: domain);
        return BrepConverter.ToRecordWithRadialUses(new(sheet.Vertices.ToArray(), sheet.Edges.ToArray(), sheet.Loops.ToArray(),
            [face], sheet.Shells.ToArray(), sheet.Regions.ToArray()));
    }

    private static async Task Verify(double[] native, BrepRecord record)
    {
        var body = BrepConverter.ToKernel(record);
        var seams = Enumerable.Range(0, body.Edges.Length).Count(i => IsSeam(body, new(i)));
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(BrepOperations.GetOpenEdges(record).Length).IsEqualTo((int)native[3]);
        await Assert.That(seams).IsEqualTo((int)native[4]);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native[5]).Within(1e-7);
        await Assert.That(body.CheckTopology()).IsEmpty();
    }

    private static bool IsSeam(Brep body, BrepEdgeId edge)
    {
        var uses = body.GetRadialEdgeUses(edge);
        return uses.Length == 2 && uses[0].Face == uses[1].Face;
    }

    private static double ReadTrimGap(Brep body)
    {
        double gap = 0;
        foreach (var face in body.Faces)
        {
            foreach (var id in face.Loops)
            {
                var loop = body.GetLoop(id);
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    var trim = loop.GetTrim(i);
                    var edge = body.GetEdge(trim.Edge!.Value);
                    var pcurve = trim.ParameterCurve;
                    for (var station = 0; station <= 8; station++)
                    {
                        var fraction = station / 8d;
                        var uv = pcurve.Evaluate(double.Lerp(pcurve.DomainStart, pcurve.DomainEnd, fraction));
                        var point = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                        gap = Math.Max(gap, face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length);
                    }
                }
            }
        }
        return gap;
    }
}
