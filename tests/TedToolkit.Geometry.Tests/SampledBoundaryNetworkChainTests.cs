using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

/// <summary>Tests the directed chord measure used by portable boundary edge chains.</summary>
public sealed class SampledBoundaryNetworkChainTests
{
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_sample_the_conditioned_join_and_keep_the_exact_sketch_join(bool curvature, bool reversed)
    {
        var domain = new FaceDomainRecord(0, 0, 3, 1);
        var support = CreatePlane(domain);
        ImmutableArray<Coordinate3> controls = reversed ?
            [new(2, 1, 0), new(1, 0, 0), new(0, 0, 0)] :
            [new(0, 0, 0), new(1, 0, 0), new(2, 1, 0)];
        var quadratic = new BoundaryNetworkPieceRecord(new SplineCurveRecord(2, controls, [0, 0, 0, 1, 1, 1], []), new(0, 1),
            reversed);
        var line = new BoundaryNetworkPieceRecord(new SegmentRecord(new(2, 1, 0), new(3, 1, 0)), new(0, 1));
        ImmutableArray<BoundaryNetworkFaceEdgeRecord> sides =
            [new(quadratic, support, domain, AlongFaceLoop: true), new(line, support, domain, AlongFaceLoop: true)];
        BoundaryNetworkCurveRecord record = curvature ? new BoundaryNetworkCurveRecord.CurvatureChain(sides) :
            new BoundaryNetworkCurveRecord.TangentChain(sides);

        var sampled = BoundaryNetworkCurveConverter.ToKernel(record);
        var exact = BoundaryNetworkCurveConverter.ToKernel(new BoundaryNetworkCurveRecord.Chain([quadratic, line]));

        // The quadratic goes through (2t, t², 0). Its 16 chords sum to 2.2953569517379817, followed by one unit of line.
        await Assert.That(sampled.JointParameters.Length).IsEqualTo(1);
        await Assert.That(sampled.JointParameters[0]).IsEqualTo(0.6965427373588173).Within(1e-12);
        await Assert.That(exact.JointParameters[0]).IsEqualTo(0.696563933930773).Within(1e-12);
        await Assert.That(sampled.Spline.Evaluate(0)).IsEqualTo(new Point3d(0, 0, 0));
        await Assert.That(sampled.Spline.Evaluate(sampled.JointParameters[0]).OffsetFrom(new(2, 1, 0)).Length).IsLessThan(1e-12);
        await Assert.That(sampled.Spline.Evaluate(1)).IsEqualTo(new Point3d(3, 1, 0));
    }

    [Test]
    public async Task Should_accept_1001_conditioned_edges_and_refuse_1001_sketch_pieces()
    {
        const int pieceCount = 1001;
        var domain = new FaceDomainRecord(0, -1, pieceCount, 1);
        var support = CreatePlane(domain);
        var pieces = ImmutableArray.CreateBuilder<BoundaryNetworkPieceRecord>(pieceCount);
        var sides = ImmutableArray.CreateBuilder<BoundaryNetworkFaceEdgeRecord>(pieceCount);
        for (var i = 0; i < pieceCount; i++)
        {
            var piece = new BoundaryNetworkPieceRecord(new SegmentRecord(new(i, 0, 0), new(i + 1, 0, 0)), new(0, 1));
            pieces.Add(piece);
            sides.Add(new(piece, support, domain, AlongFaceLoop: true));
        }

        var sampled = BoundaryNetworkCurveConverter.ToKernel(new BoundaryNetworkCurveRecord.TangentChain(sides.MoveToImmutable()));
        var sketch = new BoundaryNetworkCurveRecord.Chain(pieces.MoveToImmutable());

        await Assert.That(sampled.JointParameters.Length).IsEqualTo(pieceCount - 1);
        await Assert.That(sampled.JointParameters[^1]).IsEqualTo((pieceCount - 1d) / pieceCount).Within(1e-12);
        await Assert.That(sampled.Spline.Evaluate(1)).IsEqualTo(new Point3d(pieceCount, 0, 0));
        await Assert.That(() => BoundaryNetworkCurveConverter.ToKernel(sketch)).Throws<ArgumentException>();
    }

    /// <summary>Verifies that the positional chain retains the reversed spline interval and uses the sampled join after JSON round trip.</summary>
    [Test]
    public async Task Should_sample_the_reversed_parameter_curve_of_an_aliased_G0_edge()
    {
        // The analytic label uses angles, while the B-rep trim is on this spline's [2, 4] interval.
        var quarterArc = new SplineCurveRecord(2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)],
            [2, 2, 2, 4, 4, 4], [1, Math.Sqrt(.5), 1]);
        var edge = new EdgeRecord(quarterArc, 2, 4, null, null, false, null)
        {
            CurveLabel = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 1),
        };
        ImmutableArray<BoundaryNetworkPieceRecord> pieces =
        [
            new(edge.Curve, new(edge.Start, edge.End), IsReversed: true),
            new(new SegmentRecord(new(1, 0, 0), new(1, -1, 0)), new(0, 1)),
        ];
        BoundaryNetworkCurveRecord[] authored = [new BoundaryNetworkCurveRecord.EdgeChain(pieces),
            new BoundaryNetworkCurveRecord.Chain(pieces)];
        var json = JsonSerializer.Serialize(authored);
        using var wire = JsonDocument.Parse(json);
        var loaded = JsonSerializer.Deserialize<BoundaryNetworkCurveRecord[]>(json)!;

        await Assert.That(wire.RootElement[0].GetProperty("$type").GetString()).IsEqualTo("edgeChain");
        await Assert.That(wire.RootElement[1].GetProperty("$type").GetString()).IsEqualTo("chain");
        await Assert.That(loaded[0]).IsTypeOf<BoundaryNetworkCurveRecord.EdgeChain>();
        var sampled = BoundaryNetworkCurveConverter.ToKernel(loaded[0]);
        var exact = BoundaryNetworkCurveConverter.ToKernel(loaded[1]);

        // Evaluating the rational quadratic at sixteen equal parameter steps gives 1.570161497219845 units.
        await Assert.That(sampled.JointParameters.Length).IsEqualTo(1);
        await Assert.That(sampled.JointParameters[0]).IsEqualTo(0.6109193912204722).Within(1e-12);
        await Assert.That(exact.JointParameters[0]).IsEqualTo(Math.PI / (Math.PI + 2)).Within(1e-12);
        await Assert.That(sampled.Spline.Evaluate(0).OffsetFrom(new(0, 1, 0)).Length).IsLessThan(1e-12);
        await Assert.That(sampled.Spline.Evaluate(sampled.JointParameters[0]).OffsetFrom(new(1, 0, 0)).Length).IsLessThan(1e-12);
        await Assert.That(sampled.Spline.Evaluate(1).OffsetFrom(new(1, -1, 0)).Length).IsLessThan(1e-12);
    }

    /// <summary>Verifies that a portable positional edge chain and an ordinary section loft through the sampled join.</summary>
    [Test]
    public async Task Should_loft_a_G0_edge_chain_through_its_sampled_join()
    {
        const double fitTolerance = 1e-5;
        var quadratic = new SplineCurveRecord(2, [new(0, 0, 0), new(1, 0, 0), new(2, 1, .5)],
            [0, 0, 0, 1, 1, 1], []);
        BoundaryNetworkCurveRecord[] sections =
        [
            new BoundaryNetworkCurveRecord.EdgeChain(
            [
                new(quadratic, new(0, 1)),
                new(new SegmentRecord(new(2, 1, .5), new(3, 2, 1)), new(0, 1)),
            ]),
            new BoundaryNetworkCurveRecord.Points([new(0, 4, 2), new(3, 4, 2)]),
        ];

        var fit = SurfaceOperations.CreateBoundaryNetworkSurface(sections, [], 1e-6, fitTolerance);
        var surface = SurfaceConverter.ToKernel(fit.Surface);

        // The sixteen chords of (2t, t², t²/2) sum to 2.3605465916793125, followed by a segment of length 1.5.
        const double sampledJoint = 0.6114539834247902;
        var join = new Point3d(2, 1, .5);
        var opposite = new Point3d(3 * sampledJoint, 4, 2);
        var middle = new Point3d((join.X + opposite.X) / 2, 2.5, 1.25);
        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(fitTolerance);
        await Assert.That(surface.Evaluate(sampledJoint, 0).OffsetFrom(join).Length).IsLessThan(fitTolerance);
        await Assert.That(surface.Evaluate(sampledJoint, 1).OffsetFrom(opposite).Length).IsLessThan(fitTolerance);
        await Assert.That(surface.Evaluate(sampledJoint, .5).OffsetFrom(middle).Length).IsLessThan(fitTolerance);
    }

    /// <summary>Verifies refusal of a nonfinite trim and the managed policy for gaps between edge pieces.</summary>
    [Test]
    [Arguments(double.NaN, 1d)]
    [Arguments(0d, 1.25d)]
    public async Task Should_refuse_a_G0_edge_chain_with_a_nonfinite_trim_or_a_gap(double intervalStart, double nextStart)
    {
        BoundaryNetworkCurveRecord[] sections =
        [
            new BoundaryNetworkCurveRecord.EdgeChain(
            [
                new(new SegmentRecord(new(0, 0, 0), new(1, 0, 0)), new(intervalStart, 1)),
                new(new SegmentRecord(new(nextStart, 0, 0), new(2, 0, 0)), new(0, 1)),
            ]),
            new BoundaryNetworkCurveRecord.Points([new(0, 2, 0), new(2, 2, 0)]),
        ];

        var failure = await Assert.That(() => SurfaceOperations.CreateBoundaryNetworkSurface(sections, [], 1e-6, 1e-5))
            .Throws<ArgumentException>();
        await Assert.That(failure!.ParamName).IsEqualTo("pieces");
    }

    private static SplineSurfaceRecord CreatePlane(FaceDomainRecord domain)
    {
        var chart = new Bounds2d(domain.UStart, domain.VStart, domain.UEnd, domain.VEnd);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(chart);
        return (SplineSurfaceRecord)SurfaceConverter.ToRecord(plane);
    }
}
