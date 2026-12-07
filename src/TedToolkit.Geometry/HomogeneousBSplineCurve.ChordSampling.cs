namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    /// <summary>Samples a directed trim with a certified maximum curve-to-chord deviation.</summary>
    /// <param name="startParameter">The first parameter in the active domain.</param>
    /// <param name="endParameter">The distinct last parameter in the active domain.</param>
    /// <param name="tolerance">The positive finite model-space deviation bound.</param>
    /// <param name="maximumPoints">The maximum number of samples, from two through 32,768.</param>
    /// <param name="samples">The ordered parameter and point pairs on success, or an empty array.</param>
    /// <remarks>The path includes both endpoints, every interior knot, and a baseline division into eight parameter intervals.
    /// The certificate requires degree one through sixteen, positive weights and continuity over the trim.</remarks>
    public bool TrySampleByChordDeviation(double startParameter, double endParameter, double tolerance, int maximumPoints,
        out CurveSample3d[] samples) =>
        CertifiedCurveSegments.TrySampleFormCurve(this, startParameter, endParameter, tolerance, maximumPoints, out samples);

    /// <inheritdoc cref="BSplineCurve.SampleByChordLength(int, double)"/>
    public (CurveSample3d[] Samples, double RelativeChordError) SampleByChordLength(int segmentCount,
        double relativeTolerance = 1e-3) => SampleByChordLength(DomainStart, DomainEnd, segmentCount, relativeTolerance);

    /// <inheritdoc cref="BSplineCurve.SampleByChordLength(double, double, int, double)"/>
    public (CurveSample3d[] Samples, double RelativeChordError) SampleByChordLength(double startParameter,
        double endParameter, int segmentCount, double relativeTolerance = 1e-3) =>
        SplineChordSampling.Sample(DomainStart, DomainEnd, startParameter, endParameter, segmentCount, relativeTolerance, Evaluate);
}
