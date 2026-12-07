// Adapts SolidCore's eval/pcurve.rs::restart_curve.

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    /// <summary>Moves the start of a closed positive-weight spline to an interior parameter.</summary>
    /// <param name="start">A parameter strictly inside the active interval.</param>
    /// <returns>
    /// The original tail followed by the original head, with the head's parameters increased by
    /// the active interval length. Each span keeps its original parameter speed.
    /// </returns>
    /// <remarks>
    /// The old seam becomes an interior knot with multiplicity equal to the degree.
    /// Its endpoints must agree coordinate by coordinate within homogeneous rounding.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The new start is outside the open domain.</exception>
    /// <exception cref="InvalidOperationException">The curve has degree zero, nonpositive weights, or an open seam.</exception>
    /// <exception cref="ArithmeticException">The rotated knot or control net exceeds double precision.</exception>
    public HomogeneousBSplineCurve MoveSeam(double start)
    {
        var a = DomainStart;
        var b = DomainEnd;
        if (!(a < start && start < b))
            throw new ArgumentOutOfRangeException(nameof(start), "The new seam must lie inside the active domain.");
        if (Degree == 0 || Array.Exists(_controls, control => control.Weight <= 0))
            throw new InvalidOperationException("Moving a seam requires a positive-degree spline with positive weights.");

        var tail = Extract(new(start, b));
        var head = Extract(new(a, start));
        var tailEnd = tail._controls[^1];
        var headStart = head._controls[0];
        if (!CoincidentSeam(tailEnd, headStart))
            throw new InvalidOperationException("The original seam endpoints do not coincide within homogeneous rounding.");

        // The join reuses the last tail control, so scale the entire head to its weight.
        var controls = new HomogeneousPoint3d[checked(tail._controls.Length + head._controls.Length - 1)];
        tail._controls.CopyTo(controls, 0);
        var factor = ScaledNumber.From(tailEnd.Weight).Divide(ScaledNumber.From(headStart.Weight));
        for (var i = 1; i < head._controls.Length; i++)
        {
            var control = head._controls[i];
            var mapped = ProjectiveControl.From(control).Scale(factor).ToPoint();
            if (!(mapped.Weight > 0) ||
                (control.Numerator.X != 0 && mapped.Numerator.X == 0) ||
                (control.Numerator.Y != 0 && mapped.Numerator.Y == 0) ||
                (control.Numerator.Z != 0 && mapped.Numerator.Z == 0))
                throw new ArithmeticException("Scaling the two sides of the seam loses a homogeneous control coordinate.");
            controls[tail._controls.Length - 1 + i] = mapped;
        }

        var period = b - a;
        var shifted = new double[head._knots.Length];
        for (var i = 0; i < shifted.Length; i++)
            shifted[i] = head._knots[i] + period;
        // Anchor the join at the unchanged old end even if a + (b - a) rounds differently.
        shifted.AsSpan(0, Degree + 1).Fill(b);
        SplineKnots.ValidateMappedKnots(head._knots, shifted);
        var knots = new double[checked(controls.Length + Degree + 1)];
        tail._knots.AsSpan(0, tail._knots.Length - 1).CopyTo(knots);
        shifted.AsSpan(Degree + 1).CopyTo(knots.AsSpan(tail._knots.Length - 1));
        if (!double.IsFinite(knots[^1] - knots[0]))
            throw new ArithmeticException("The rotated parameter interval exceeds the finite range.");
        return new(Degree, controls, knots);
    }

    private static bool CoincidentSeam(HomogeneousPoint3d a, HomogeneousPoint3d b)
    {
        return Overlaps(a.Numerator.X, b.Numerator.X) &&
               Overlaps(a.Numerator.Y, b.Numerator.Y) &&
               Overlaps(a.Numerator.Z, b.Numerator.Z);

        bool Overlaps(double x, double y)
        {
            // One rounded coordinate product followed by one rounded Cartesian division.
            var lowA = Math.BitDecrement(Math.BitDecrement(x) / a.Weight);
            var highA = Math.BitIncrement(Math.BitIncrement(x) / a.Weight);
            var lowB = Math.BitDecrement(Math.BitDecrement(y) / b.Weight);
            var highB = Math.BitIncrement(Math.BitIncrement(y) / b.Weight);
            return double.IsFinite(lowA) && double.IsFinite(highA) &&
                   double.IsFinite(lowB) && double.IsFinite(highB) &&
                   lowA <= highB && lowB <= highA;
        }
    }
}
