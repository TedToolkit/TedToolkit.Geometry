namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Samples the active domain at approximately equal consecutive chord lengths.</summary>
    /// <param name="segmentCount">The number of chords, at least two.</param>
    /// <param name="relativeTolerance">The finite, nonnegative target deviation from the mean chord length.</param>
    /// <returns>The samples and their measured relative chord error.</returns>
    public (CurveSample3d[] Samples, double RelativeChordError) SampleByChordLength(int segmentCount,
        double relativeTolerance = 1e-3) => SampleByChordLength(DomainStart, DomainEnd, segmentCount, relativeTolerance);

    /// <summary>Samples a directed parameter interval at approximately equal consecutive chord lengths.</summary>
    /// <param name="startParameter">The first parameter in the closed active domain.</param>
    /// <param name="endParameter">The last parameter in the closed active domain.</param>
    /// <param name="segmentCount">The number of chords, at least two.</param>
    /// <param name="relativeTolerance">The finite, nonnegative target deviation from the mean chord length.</param>
    /// <returns>
    /// The ordered samples and the maximum absolute chord deviation divided by the mean chord length.
    /// The error is zero when all chords are zero. If the tolerance is unattained, the best measured samples are returned.
    /// </returns>
    /// <remarks>
    /// The result contains both interval endpoints and has one more sample than <paramref name="segmentCount"/>.
    /// The lower endpoint and interior parameters use right-hand values. The upper endpoint uses its left-hand value.
    /// A point interval repeats its right-hand value.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">A parameter, segment count, or tolerance is outside its supported range.</exception>
    /// <exception cref="ArithmeticException">Distinct sample parameters or finite sample positions cannot be represented.</exception>
    public (CurveSample3d[] Samples, double RelativeChordError) SampleByChordLength(double startParameter,
        double endParameter, int segmentCount, double relativeTolerance = 1e-3) =>
        SplineChordSampling.Sample(DomainStart, DomainEnd, startParameter, endParameter, segmentCount, relativeTolerance, Evaluate);
}
