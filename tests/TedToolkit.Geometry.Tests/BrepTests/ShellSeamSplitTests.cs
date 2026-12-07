using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class ShellSeamSplitTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_join_and_restore_a_pair_of_analytic_strips_across_their_authored_meridian(bool tapered)
    {
        var (source, split) = CreatePair(tapered);
        var before = source.GetFaceArea(new(0), 1e-8) + source.GetFaceArea(new(1), 1e-8);

        await Assert.That(source.CheckTopology()).IsEmpty();
        await Assert.That(source.TryJoinShellSeamSplit(split, [new(0)], CancellationToken.None)).IsNull();
        await Assert.That(source.TryJoinShellSeamSplit(new(0), [], CancellationToken.None)).IsNull();
        var joined = source.TryJoinShellSeamSplit(split, [], CancellationToken.None) ??
            throw new InvalidOperationException("The common natural seam could not be joined.");
        await Assert.That(joined.CheckTopology()).IsEmpty();
        await Assert.That(joined.Faces.Length).IsEqualTo(1);
        await Assert.That(joined.Edges.Length).IsLessThan(source.Edges.Length);
        await Assert.That(joined.GetFaceArea(new(0), 1e-8)).IsEqualTo(before).Within(1e-8);
        var frame = joined.GetFace(new(0)).SurfaceLabel switch
        {
            CylinderFaceLabel cylinder => cylinder.Frame,
            ConeFaceLabel cone => cone.Frame,
            _ => throw new InvalidOperationException("The joined strip lost its analytic support."),
        };
        await Assert.That(frame.XAxis.Add(Frame3d.Identity.XAxis).Length).IsLessThan(1e-9);

        var record = BrepConverter.ToRecordWithRadialUses(joined);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record).TryRestoreShellSeamSplit(new(0), Frame3d.Identity.XAxis, CancellationToken.None) ??
            throw new InvalidOperationException("The original seam could not be restored.");
        await Assert.That(restored.CheckTopology()).IsEmpty();
        await Assert.That(restored.Faces.Length).IsEqualTo(2);
        var restoredArea = restored.GetFaceArea(new(0), 1e-8) + restored.GetFaceArea(new(1), 1e-8);
        await Assert.That(restoredArea).IsEqualTo(before).Within(1e-8);
    }

    private static (Brep Body, BrepEdgeId Split) CreatePair(bool tapered)
    {
        var primitive = tapered ? BrepPrimitives.CreateCone(Frame3d.Identity, 3, 2, 2.5)
            : BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 2.5);
        var flank = primitive.Faces.ToArray().Single(face => face.SurfaceLabel is CylinderFaceLabel or ConeFaceLabel);
        var form = flank.NurbsForm;
        var domain = form.ActiveSurfaceBounds;
        var u = domain.U;
        var v = domain.V;
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var vertexIds = new Dictionary<Point2d, BrepVertexId>();
        BrepEdgeId? split = null;
        var first = ReadLoop(u.Min, u.Evaluate(.25));
        var second = ReadLoop(u.Evaluate(.75), u.Max);
        BrepFace[] faces =
        [
            new(form, [new(0)], firstSideIsReversed: false,
                modeledDomain: new(u.Min, v.Min, u.Evaluate(.25), v.Max), surfaceLabel: flank.SurfaceLabel),
            new(form, [new(1)], firstSideIsReversed: false,
                modeledDomain: new(u.Evaluate(.75), v.Min, u.Max, v.Max), surfaceLabel: flank.SurfaceLabel),
        ];
        return (new([.. vertices], [.. edges], [first, second], faces,
            [new(new(0), [new(new(0), false), new(new(0), true), new(new(1), false), new(new(1), true)])],
            [new(true, [new(0)])]), split!.Value);

        BrepLoop ReadLoop(double low, double high)
        {
            Point2d[] boundary = [new(low, v.Min), new(high, v.Min), new(high, v.Max), new(low, v.Max)];
            var uses = new BrepEdgeUse[boundary.Length];
            for (var i = 0; i < boundary.Length; i++)
            {
                var a = boundary[i];
                var b = boundary[(i + 1) % boundary.Length];
                var alongU = a.Y == b.Y;
                var reversed = alongU ? a.X > b.X : a.Y > b.Y;
                var (from, to) = reversed ? (b, a) : (a, b);
                var shared = !alongU && (from.X == u.Min || from.X == u.Max);
                var interval = alongU ? new ParameterInterval(from.X, to.X) : new ParameterInterval(from.Y, to.Y);
                var id = shared ? split : null;
                if (id is null)
                {
                    id = new(edges.Count);
                    var curve = alongU ? form.CreateIsoCurveAtV(from.Y) : form.CreateIsoCurveAtU(from.X);
                    edges.Add(new(curve.Extract(interval), interval, ReadVertex(from), ReadVertex(to)));
                    if (shared)
                        split = id;
                }
                uses[i] = new(id.Value, reversed, BrepPrimitives.RingIsoTrim(new(from.X, from.Y, 0), new(to.X, to.Y, 0), interval));
            }
            return new(uses);
        }

        BrepVertexId ReadVertex(Point2d position)
        {
            if (position.X == u.Max)
                position = position with { X = u.Min };
            if (vertexIds.TryGetValue(position, out var index))
                return index;
            index = new(vertices.Count);
            vertexIds.Add(position, index);
            vertices.Add(new(form.Evaluate(position.X, position.Y)));
            return index;
        }
    }
}
