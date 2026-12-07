// Adapts the record edge sampling and distance iteration in SolidCore eval/query.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A sampled point on a spatial B-rep edge.</summary>
/// <param name="Parameter">The parameter in the edge's source curve.</param>
/// <param name="Point">The position in model coordinates.</param>
public readonly record struct BrepEdgeSample(double Parameter, Point3d Point);

public sealed partial class Brep
{
    private const int EdgeSampleDepthLimit = 16;
    private const int EdgeSampleBudget = 4096;
    private static readonly double EdgeSampleMinimumTangentDot = Math.Cos(Math.Tau / 20);

    /// <summary>Returns ordered samples along an edge's trimmed parameter interval.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="sag">The finite nonnegative midpoint deviation in model units, floored at 1e-12.</param>
    /// <returns>Samples in parameter order, including both endpoints.</returns>
    /// <remarks>Straight lines return only the endpoints. Other curves split where the midpoint leaves the chord
    /// or the end tangents turn too far. The samples are approximate and subdivision has a finite work limit.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or sag is invalid.</exception>
    /// <exception cref="ArithmeticException">A sampled point or a deviation is not finite.</exception>
    public BrepEdgeSample[] SampleEdgeBySag(BrepEdgeId edge, double sag)
    {
        var source = RequireEdgeForQuery(edge);
        if (!(sag >= 0 && double.IsFinite(sag)))
            throw new ArgumentOutOfRangeException(nameof(sag));
        sag = Math.Max(sag, 1e-12);

        var curve = source.Curve;
        var start = ReadSample(source.Interval.Min);
        var end = ReadSample(source.Interval.Max);
        if (curve is Line3d or LineSegment3d || start.Parameter == end.Parameter)
            return [start, end];

        var result = new List<BrepEdgeSample> { start };
        var pending = new Stack<(BrepEdgeSample Start, BrepEdgeSample End, int Depth)>();
        pending.Push((start, end, 0));
        while (pending.TryPop(out var span))
        {
            var midpoint = span.Start.Parameter / 2 + span.End.Parameter / 2;
            if (span.Depth < EdgeSampleDepthLimit && result.Count + pending.Count < EdgeSampleBudget &&
                span.Start.Parameter < midpoint && midpoint < span.End.Parameter)
            {
                var middle = ReadSample(midpoint);
                var chord = span.End.Point.OffsetFrom(span.Start.Point);
                var offset = middle.Point.OffsetFrom(span.Start.Point);
                var deviation = chord.TryNormalizeDirection(out var direction) ? offset.Cross(direction).Length : offset.Length;
                if (!double.IsFinite(deviation))
                    throw new ArithmeticException("The edge midpoint deviation is outside the finite model range.");
                if (deviation > sag || span.Depth == 0 && chord.Length <= sag || TurnsTooFar(span.Start.Parameter, span.End.Parameter))
                {
                    pending.Push((middle, span.End, span.Depth + 1));
                    pending.Push((span.Start, middle, span.Depth + 1));
                    continue;
                }
            }
            result.Add(span.End);
        }
        return result.ToArray();

        BrepEdgeSample ReadSample(double parameter)
        {
            var point = curve.Evaluate(parameter);
            if (!point.IsFinite)
                throw new ArithmeticException("The sampled edge point is outside the finite model range.");
            return new(parameter, point);
        }

        bool TurnsTooFar(double a, double b) => curve is not SurfaceIntersectionCurve3d &&
            (!curve.EvaluateJet(a, SplineKnotSide.Right).FirstDerivative.TryNormalizeDirection(out var first) ||
             !curve.EvaluateJet(b, SplineKnotSide.Right).FirstDerivative.TryNormalizeDirection(out var last) ||
             first.Dot(last) < EdgeSampleMinimumTangentDot);
    }

    /// <summary>Estimates the distance to an edge by refining its closest sample along the curve.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="point">A finite model-space point.</param>
    /// <param name="sag">The sampling tolerance used to seed refinement.</param>
    /// <returns>The shortest distance observed during sampling and local refinement.</returns>
    /// <remarks>The local solve can miss another minimum. A procedural intersection uses the samples alone.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, point, or sag is invalid.</exception>
    /// <exception cref="ArithmeticException">A sampled point or a distance is not finite.</exception>
    public double EstimateDistanceToEdge(BrepEdgeId edge, Point3d point, double sag)
    {
        if (!point.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(point));
        var source = RequireEdgeForQuery(edge);
        var samples = SampleEdgeBySag(edge, sag);
        var best = double.PositiveInfinity;
        var parameter = source.Interval.Min;
        foreach (var sample in samples)
        {
            var distance = sample.Point.OffsetFrom(point).Length;
            if (distance < best)
                (best, parameter) = (distance, sample.Parameter);
        }
        if (!double.IsFinite(best))
            throw new ArithmeticException("The sampled distance is outside the finite model range.");
        if (source.Curve is SurfaceIntersectionCurve3d)
            return best;

        for (var step = 0; step < 32; step++)
        {
            var jet = source.Curve.EvaluateJet(parameter, SplineKnotSide.Right);
            var offset = jet.Position.OffsetFrom(point);
            if (!offset.IsFinite)
                break;
            best = Math.Min(best, offset.Length);
            if (!jet.FirstDerivative.TryGetLengthAndDirection(out var speed, out var tangent) || speed <= 1e-150)
                break;
            var next = source.Interval.Clamp(parameter - offset.Dot(tangent) / speed);
            if (!double.IsFinite(next) || Math.Abs(next - parameter) <= 1e-15 * (1 + Math.Abs(parameter)))
                break;
            parameter = next;
        }
        return best;
    }
}
