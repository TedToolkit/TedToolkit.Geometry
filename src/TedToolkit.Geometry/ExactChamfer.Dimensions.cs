// Adapts SolidCore's surface/procedural_blend/chamfer.rs. See NOTICE.

namespace TedToolkit.Geometry;

public abstract partial record ExactChamfer
{
    /// <summary>Gets the two setbacks along the supports at the reference wedge.</summary>
    /// <returns>The distances on the first and second support, in that order.</returns>
    /// <exception cref="InvalidOperationException">A size or angle is invalid or a setback exceeds the finite range.</exception>
    /// <exception cref="NotSupportedException">The request uses an unsupported size type.</exception>
    public (double First, double Second) GetSetbacks()
    {
        if (!IsWedge(WedgeAngleRadians))
            throw new InvalidOperationException("The wedge angle must lie between zero and π.");

        (double First, double Second) setbacks = this switch
        {
            SetbackChamfer sizes => (sizes.FirstDistance, sizes.SecondDistance),
            ChordChamfer size => ReadEqualSetbacks(size.Length / (2 * Math.Sin(.5 * WedgeAngleRadians))),
            AngledChamfer size when IsPositive(size.AngleRadians) && size.AngleRadians + WedgeAngleRadians < Math.PI
                => (size.Distance, size.Distance * Math.Sin(size.AngleRadians) / Math.Sin(WedgeAngleRadians + size.AngleRadians)),
            AngledChamfer => throw new InvalidOperationException("The chamfer angle must lie between zero and π minus the wedge angle."),
            _ => throw new NotSupportedException("Unsupported chamfer size type."),
        };
        if (!IsPositive(setbacks.First) || !IsPositive(setbacks.Second))
            throw new InvalidOperationException("The two setbacks must be finite and positive.");
        return setbacks;

        static (double First, double Second) ReadEqualSetbacks(double distance) => (distance, distance);
    }

    /// <summary>Gets the unsigned normal offsets that locate the two rails at the reference wedge.</summary>
    /// <returns>The normal offsets on the first and second support, in that order.</returns>
    /// <exception cref="InvalidOperationException">A dimension is invalid or the setbacks yield a nonpositive or nonfinite offset.</exception>
    /// <exception cref="NotSupportedException">The request uses an unsupported size type.</exception>
    public (double First, double Second) GetNormalOffsets()
    {
        var (first, second) = GetSetbacks();
        var (sine, cosine) = Math.SinCos(WedgeAngleRadians);
        var firstOffset = (second - first * cosine) / sine;
        var secondOffset = (first - second * cosine) / sine;
        if (!IsPositive(firstOffset) || !IsPositive(secondOffset))
            throw new InvalidOperationException("Each setback must exceed the other setback multiplied by the wedge cosine.");
        return (firstOffset, secondOffset);
    }

    internal bool MatchesNormalOffsets(double first, double second)
    {
        try
        {
            var offsets = GetNormalOffsets();
            var setbacks = GetSetbacks();
            var relative = 64 * (double.BitIncrement(1) - 1);
            var room = (relative * setbacks.First + relative * setbacks.Second) / Math.Sin(WedgeAngleRadians);
            return Math.Abs(Math.Abs(first) - offsets.First) <= room && Math.Abs(Math.Abs(second) - offsets.Second) <= room;
        }
        catch (InvalidOperationException)
        {
            return false;
        }
    }

    /// <summary>Creates the two-setback description corresponding to a pair of positive normal offsets.</summary>
    /// <param name="firstOffset">The normal offset of the first support.</param>
    /// <param name="secondOffset">The normal offset of the second support.</param>
    /// <param name="wedgeAngleRadians">The reference wedge angle in (0, π).</param>
    /// <exception cref="ArgumentOutOfRangeException">An offset or the wedge angle is outside its valid range.</exception>
    /// <exception cref="ArgumentException">The offsets yield a nonpositive or nonfinite setback.</exception>
    public static SetbackChamfer FromNormalOffsets(double firstOffset, double secondOffset, double wedgeAngleRadians)
    {
        if (!IsPositive(firstOffset))
            throw new ArgumentOutOfRangeException(nameof(firstOffset));
        if (!IsPositive(secondOffset))
            throw new ArgumentOutOfRangeException(nameof(secondOffset));
        if (!IsWedge(wedgeAngleRadians))
            throw new ArgumentOutOfRangeException(nameof(wedgeAngleRadians));
        var (sine, cosine) = Math.SinCos(wedgeAngleRadians);
        var first = (secondOffset + firstOffset * cosine) / sine;
        var second = (firstOffset + secondOffset * cosine) / sine;
        if (!IsPositive(first) || !IsPositive(second))
            throw new ArgumentException("The offsets must yield finite positive setbacks.");
        return new(first, second, wedgeAngleRadians);
    }

    private static bool IsWedge(double angle) => angle > 0 && angle < Math.PI;

    private static bool IsPositive(double value) => value > 0 && double.IsFinite(value);
}
