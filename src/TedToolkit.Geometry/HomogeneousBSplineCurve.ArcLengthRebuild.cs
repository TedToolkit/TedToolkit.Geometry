namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    /// <inheritdoc cref="BSplineCurve.RebuildByArcLength(int, double, double, bool)"/>
    public CurveArcLengthRebuildResult RebuildByArcLength(int segmentCount = 0, double relativeChordTolerance = 1e-3,
        double relativeLengthTolerance = 1e-8, bool measureDeviation = true)
    {
        var count = BSplineCurve.ResolveRebuildSegmentCount(segmentCount, _controls.Length, relativeChordTolerance);
        var source = ReparameterizeByArcLength(relativeLengthTolerance);
        var sampling = source.SampleByChordLength(count, relativeChordTolerance);
        return BSplineCurve.CompleteArcLengthRebuild(sampling, source.EvaluateWithDerivative(source.DomainStart).Derivative,
            source.EvaluateWithDerivative(source.DomainEnd, SplineKnotSide.Left).Derivative, source.Evaluate, measureDeviation);
    }
}
