using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class ProjectedSlitTests
{
    [Test]
    [Arguments("anchored-left", -1, .5, .25, .25, ProjectedTrimMode.KeepReferenceSide)]
    [Arguments("anchored-right", -1, .5, .75, .25, ProjectedTrimMode.KeepReferenceSide)]
    [Arguments("anchored-reversed", .5, -1, .25, .25, ProjectedTrimMode.Split)]
    [Arguments("anchored-remove", -1, .5, .25, .25, ProjectedTrimMode.RemoveReferenceSide)]
    [Arguments("pentagon-left", -1, .5, .25, .4, ProjectedTrimMode.KeepReferenceSide)]
    [Arguments("pentagon-right", -1, .5, .75, .25, ProjectedTrimMode.KeepReferenceSide)]
    [Arguments("detached-split", .25, .75, .25, .5, ProjectedTrimMode.Split)]
    [Arguments("detached-keep", .25, .75, .25, .5, ProjectedTrimMode.KeepReferenceSide)]
    public async Task Should_keep_the_native_slit_and_use_the_reference_to_select_the_undivided_face(string name,
        double y0, double y1, double x, double y, ProjectedTrimMode mode)
    {
        var native = await SolidCoreReference.ReadObservations("projected_slits", "TEDTOOLKIT_PROJECTED_SLITS_REFERENCE");
        var counts = native[$"{name}-inserted"];
        var slit = native[$"{name}-slits"];
        Point3d[] corners = name.StartsWith("pentagon", StringComparison.Ordinal)
            ? [new(.6, 0, 0), new(1, 0, 0), new(1, 1, 0), new(0, 1, 0), new(0, .6, 0)]
            : [default, new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)];
        var curves = Enumerable.Range(0, corners.Length)
            .Select(i => (ICurve3d)new LineSegment3d(corners[i], corners[(i + 1) % corners.Length])).ToArray();
        var source = BrepPrimitives.CreatePlanarFaces(curves);
        var cutter = new LineSegment3d(new(.5, y0, 1), new(.5, y1, 1));
        var result = BrepOperations.ProjectAndTrim(BrepConverter.ToRecordWithRadialUses(source),
            CurveConverter.ToRecord(cutter), new(0, 0, 1), new(x, y, 0), mode);
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(body.Faces.Length).IsEqualTo((int)counts[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)counts[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)counts[2]);
        if (body.Faces.IsEmpty)
            return;
        var face = body.GetFace(new(0));
        await Assert.That(face.Loops.Length).IsEqualTo((int)slit[0]);
        var open = Enumerable.Range(0, body.Edges.Length).Count(i => body.IsLaminaEdge(new(i)));
        await Assert.That(open).IsEqualTo((int)counts[3]);
        var repeated = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
        {
            var uses = body.GetRadialEdgeUses(id);
            return uses.Length == 2 && uses[0].Face == uses[1].Face &&
                uses[0].LoopIndex == uses[1].LoopIndex && uses[0].IsUpper != uses[1].IsUpper;
        }).ToArray();
        await Assert.That(repeated.Length).IsEqualTo((int)slit[1]);
        var edgeId = repeated.Single();
        await Assert.That(body.GetRadialEdgeUses(edgeId)[0].LoopIndex > 0).IsEqualTo(slit[2] > 0);
        var edge = body.GetEdge(edgeId);
        var a = edge.Curve.Evaluate(edge.Interval.Min);
        var b = edge.Curve.Evaluate(edge.Interval.Max);
        await Assert.That(a.X).IsEqualTo(slit[3]).Within(1e-8);
        await Assert.That(Math.Min(a.Y, b.Y)).IsEqualTo(slit[4]).Within(1e-8);
        await Assert.That(b.X).IsEqualTo(slit[5]).Within(1e-8);
        await Assert.That(Math.Max(a.Y, b.Y)).IsEqualTo(slit[6]).Within(1e-8);
        var validity = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validity.IsValid).IsTrue().Because(string.Join(", ", validity.Findings.ToArray()));
        await Assert.That(body.GetSurfaceArea()).IsEqualTo(counts[6]).Within(1e-8);
        var mesh = BrepTessellator.TessellateAll(result);
        await Assert.That(mesh.GetFacesWithTriangles(1).Single()).IsTrue();
        var slitStart = a;
        var slitEnd = b;
        var sides = mesh.Triangles.Sum(t => ContainsSlit(t.A, t.B) + ContainsSlit(t.B, t.C) + ContainsSlit(t.C, t.A));
        await Assert.That(sides).IsEqualTo(2);
        var area = mesh.Triangles.Sum(t =>
        {
            var a = mesh.Vertices[t.A];
            var b = mesh.Vertices[t.B];
            var c = mesh.Vertices[t.C];
            return .5 * new Vector3d(b.X - a.X, b.Y - a.Y, b.Z - a.Z).Cross(new(c.X - a.X, c.Y - a.Y, c.Z - a.Z)).Length;
        });
        await Assert.That(area).IsEqualTo(counts[6]).Within(1e-8);

        int ContainsSlit(int first, int last)
        {
            var p = mesh.Vertices[first];
            var q = mesh.Vertices[last];
            var from = new Point3d(p.X, p.Y, p.Z);
            var to = new Point3d(q.X, q.Y, q.Z);
            return from.OffsetFrom(slitStart).Length < 1e-8 && to.OffsetFrom(slitEnd).Length < 1e-8 ||
                to.OffsetFrom(slitStart).Length < 1e-8 && from.OffsetFrom(slitEnd).Length < 1e-8 ? 1 : 0;
        }
    }
}
