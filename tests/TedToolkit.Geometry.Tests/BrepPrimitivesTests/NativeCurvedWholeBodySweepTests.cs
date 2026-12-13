using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class NativeCurvedWholeBodySweepTests
{
    private const string Fixture = "whole_body_sweep_curved_inputs";
    private const string Reference = "TEDTOOLKIT_WHOLE_BODY_SWEEP_CURVED_INPUTS_REFERENCE";

    [Test]
    [Arguments("bowl-sheet")]
    [Arguments("bowl-holed")]
    [Arguments("bowl-remapped")]
    public async Task Should_keep_pinned_silhouette_carriers_in_the_whole_sheet_sweep(string name)
    {
        var (record, observations) = await SolidCoreReference.ReadRecord(Fixture, Reference, name);
        var source = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(record), validateTopology: true);
        var expected = observations[$"{name}-body"];
        var displacement = new Vector3d(expected[0], expected[1], expected[2]);
        var accepted = source.TrySweepBody(displacement, out var result);

        await Assert.That(accepted).IsTrue();
        var body = result!;
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[3]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[4]);

        var actual = body.Edges.ToArray();
        var guides = observations[$"{name}-guides"];
        const int witnessSize = 13;
        for (var offset = 0; offset < guides.Length; offset += witnessSize)
        {
            var degree = (int)guides[offset];
            var tolerance = guides[offset + 1];
            var interval = new ParameterInterval(guides[offset + 2], guides[offset + 3]);
            Point3d first = new(guides[offset + 4], guides[offset + 5], guides[offset + 6]);
            Point3d middle = new(guides[offset + 7], guides[offset + 8], guides[offset + 9]);
            Point3d last = new(guides[offset + 10], guides[offset + 11], guides[offset + 12]);

            await Assert.That(HasCarrier(actual, interval, first, middle, last, degree, tolerance)).IsTrue()
                .Because($"the original cap retains the pinned guide over {interval}");
            await Assert.That(HasCarrier(actual, interval, first.Along(displacement, 1), middle.Along(displacement, 1),
                last.Along(displacement, 1), degree, tolerance)).IsTrue()
                .Because($"the translated cap retains the same native guide over {interval}");
        }
    }

    private static bool HasCarrier(BrepEdge[] edges, ParameterInterval interval, Point3d first, Point3d middle,
        Point3d last, int degree, double tolerance)
    {
        const double clockResolution = 2e-12;
        const double modelResolution = 3e-12;
        foreach (var edge in edges)
        {
            if (edge.Curve is not BSplineCurve curve || curve.Degree != degree ||
                Math.Abs(edge.Interval.Min - interval.Min) > clockResolution ||
                Math.Abs(edge.Interval.Max - interval.Max) > clockResolution || edge.Tolerance != tolerance)
                continue;
            if (curve.Evaluate(edge.Interval.Min).OffsetFrom(first).Length <= modelResolution &&
                curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(middle).Length <= modelResolution &&
                curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left).OffsetFrom(last).Length <= modelResolution)
                return true;
        }
        return false;
    }
}