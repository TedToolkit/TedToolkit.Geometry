// Adapts solidcore-tess/src/mesher/size.rs::extent and solidcore/src/eval/curve.rs::Intersection::point.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class AvailableIntersectionExtentTests
{
    private const double Chord = .01;
    private const double Length = 2.875;
    private static readonly Coordinate3 LineStart = new(-1, .5, .25);

    /// <summary>Sizes from the projected equator points on a failed trace and retains the original refusal.</summary>
    [Test]
    [Arguments("reversed", 5)]
    [Arguments("clamped", 5)]
    [Arguments("nonfinite", 6)]
    [Arguments("scaled-frame", 6)]
    public async Task Should_size_surviving_wire_from_refused_intersection_projection(string scenario, int expected)
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord("native_geometry_import", "TEDTOOLKIT_NATIVE_GEOMETRY_IMPORT_REFERENCE",
            "intersection-zero-body");
        var stock = BrepConverter.FromSolidCoreRecord(raw);
        stock.ValidateTopology(requireMatchingTrimParameters: true);
        var saved = stock.Edges.Single();
        var record = (SurfaceIntersectionCurveRecord)saved.Curve;
        var trace = (SurfaceIntersectionCurve3d)CurveConverter.ToKernel(record);
        var start = stock.Vertices[saved.StartVertex!.Value].Point;
        var end = stock.Vertices[saved.EndVertex!.Value].Point;
        await Assert.That((saved.Start, saved.End, record.Tolerance)).IsEqualTo((0d, 1d, 0d));
        await Assert.That(start).IsEqualTo(new Coordinate3(2, 0, 0));
        await Assert.That(end).IsEqualTo(new Coordinate3(0, 2, 0));

        // The archived leader is a chord. Its normal plane imposes y-x=4t-2.
        // The seed is on the positive x+y side of the R2 equator's section.
        double[] clock = [.75, .5, .25];
        var projected = clock.Select(t => EquatorPoint(t)).ToArray();
        var leaders = clock.Select(t => AsRecord(trace.Leader.Evaluate(t))).ToArray();
        for (var i = 0; i < clock.Length; i++)
        {
            await Assert.That(trace.TryEvaluate(clock[i], out var hit)).IsTrue();
            await Assert.That(Gap(AsRecord(hit.Point), projected[i])).IsLessThan(1e-12);
        }
        var nativeMidpoint = observations["intersection-zero"];
        await Assert.That(Gap(projected[1], new(nativeMidpoint[0], nativeMidpoint[1], nativeMidpoint[2]))).IsLessThan(1e-12);

        var length = scenario == "clamped" ? 2.75 : Length;
        Coordinate3[] baseline = [LineStart, AtLine(1, length), start, end,
            AtLine(.25, length), AtLine(.5, length), AtLine(.75, length)];
        await Assert.That(ExpectedNodes(baseline, length)).IsEqualTo(6);
        var (firstParameter, lastParameter) = scenario switch
        {
            "clamped" => (2d, -1d),
            "nonfinite" => (saved.Start, double.PositiveInfinity),
            _ => (saved.End, saved.Start),
        };
        if (scenario == "clamped")
        {
            // For [2,-1], native evaluates t=1,.5,0 after clamping 1.25,.5,-.25.
            await Assert.That(ExpectedNodes([.. baseline, projected[1]], length)).IsEqualTo(6);
            await Assert.That(ExpectedNodes([.. baseline, end, projected[1], start], length)).IsEqualTo(5);
            var direction = new Vector3d(-2, 2, 0);
            foreach (var t in new[] { 0d, 1d })
            {
                await Assert.That(trace.Leader.EvaluateJet(t, SplineKnotSide.Right).FirstDerivative).IsEqualTo(direction);
                await Assert.That(trace.TryEvaluate(t, out var hit)).IsTrue();
                await Assert.That(Gap(AsRecord(hit.Point), t == 0 ? start : end)).IsLessThan(1e-12);
            }
        }
        else
        {
            await Assert.That(ExpectedNodes([.. baseline, .. leaders], length)).IsEqualTo(6);
            await Assert.That(ExpectedNodes([.. baseline, .. projected], length)).IsEqualTo(5);
        }

        CurveRecord held = record;
        if (scenario == "scaled-frame")
        {
            var sphere = (SphereSurfaceRecord)record.FirstSurface;
            var scaled = sphere with { Frame = sphere.Frame with { XAxis = new(2, 0, 0), YAxis = new(0, 2, 0) } };
            held = record with { FirstSurface = scaled };
            // Native evaluates the scaled raw equator, beyond the managed orthonormal frame contract.
            await Assert.That(ExpectedNodes([.. baseline, .. clock.Select(t => EquatorPoint(t, 4))], length)).IsEqualTo(5);
            await Assert.That(() => CurveConverter.ToKernel(held)).Throws<ArgumentException>();
        }
        var rejected = saved with
        {
            Curve = held,
            Start = firstParameter,
            End = lastParameter,
            StartVertex = 2,
            EndVertex = 3,
            Uses = [],
        };
        var input = WireBody(start, end, rejected, length);
        var options = new BrepTessellationOptions(Chord) { UseFaceSizing = true };
        var control = BrepTessellator.TessellateAvailable(WireBody(start, end, null, length), options);
        await Assert.That(control.EdgeVertices[0].Length).IsEqualTo(6);

        var direct = BrepTessellator.TessellateAvailable(input, options);
        var prepared = BrepTessellator.PrepareAvailable(input, options).Evaluate();
        foreach (var mesh in new[] { direct, prepared })
        {
            var nodes = mesh.EdgeVertices[0];
            await Assert.That(nodes.Length).IsEqualTo(expected);
            await Assert.That((int?)nodes[0]).IsEqualTo(mesh.TopologicalVertices[0]);
            await Assert.That((int?)nodes[^1]).IsEqualTo(mesh.TopologicalVertices[1]);
            for (var i = 0; i < nodes.Length; i++)
                await Assert.That(Gap(mesh.Vertices[nodes[i]], AtLine(i / (nodes.Length - 1d), length))).IsLessThan(1e-12);
            await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(2);
            await Assert.That(mesh.EdgeVertices[1].IsEmpty).IsTrue();
            var refusal = mesh.UnsampledEdges.Single();
            await Assert.That(refusal.Edge).IsEqualTo(1);
            await Assert.That(refusal.Reason).Contains("finite and increasing");
            await Assert.That(mesh.Triangles.IsEmpty && mesh.UnmeshedFaces.IsEmpty && mesh.EdgeFaces.All(faces => faces.IsEmpty)).IsTrue();
        }
        await Assert.That(prepared.Vertices.SequenceEqual(direct.Vertices)).IsTrue();
        await Assert.That(prepared.UnsampledEdges.SequenceEqual(direct.UnsampledEdges)).IsTrue();
    }

    private static Coordinate3 EquatorPoint(double t, double radius = 2)
    {
        var difference = 4 * t - 2;
        var sum = Math.Sqrt(2 * radius * radius - difference * difference);
        return new((sum - difference) / 2, (sum + difference) / 2, 0);
    }

    private static BrepRecord WireBody(Coordinate3 start, Coordinate3 end, EdgeRecord? trace, double length)
    {
        var lineEnd = AtLine(1, length);
        var line = new EdgeRecord(new SegmentRecord(LineStart, lineEnd), 0, 1, 0, 1, false, null) { Uses = [] };
        return new BrepRecord(BrepRecord.CurrentVersion, [new(LineStart, null), new(lineEnd, null), new(start, null), new(end, null)],
            trace is null ? [line] : [line, trace], [], [],
            trace is null ? [new ShellRecord([], [0]), ShellRecord.FromVertex(2), ShellRecord.FromVertex(3)] :
                [new ShellRecord([], [0]), new ShellRecord([], [1])],
            [new RegionRecord(true, false, trace is null ? [new(0, false), new(1, false), new(2, false)] :
                [new(0, false), new(1, false)])]);
    }

    private static Coordinate3 AtLine(double t, double length) => new(LineStart.X + length * t, LineStart.Y, LineStart.Z);

    private static Coordinate3 AsRecord(Point3d point) => new(point.X, point.Y, point.Z);

    private static int ExpectedNodes(Coordinate3[] points, double length)
    {
        var center = new Coordinate3(points.Average(p => p.X), points.Average(p => p.Y), points.Average(p => p.Z));
        return 1 + (int)Math.Ceiling(length / Math.Max(Chord, .4 * points.Max(p => Gap(p, center))));
    }

    private static double Gap(Coordinate3 a, Coordinate3 b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
}
