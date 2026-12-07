namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    // The input is clamped and of positive degree. Add one to each knot multiplicity so the
    // Bernstein product can be recombined without changing the continuity at interior knots.
    internal HomogeneousBSplineCurve MultiplyByAffine(double start, double end)
    {
        if (start == end)
        {
            if (start == 1)
                return this;
            var scaled = new HomogeneousPoint3d[_controls.Length];
            for (var i = 0; i < scaled.Length; i++)
                scaled[i] = ProjectiveControl.From(_controls[i]).Scale(ScaledNumber.From(start)).ToPoint();
            return new(Degree, scaled, _knots);
        }

        var degree = checked(Degree + 1);
        var (knots, sections) = SplineDegreeElevation.Prepare(_knots, Degree, degree);
        var product = new HomogeneousPoint3d[knots.Length - degree - 1];
        var bezier = new ProjectiveControl[Degree + 1];
        var carry = new ProjectiveControl[Degree + 1];
        var multiplied = new ProjectiveControl[degree + 1];
        var domainStart = DomainStart;
        var width = DomainEnd - domainStart;
        foreach (var section in sections)
        {
            var source = new ProjectiveControl[section.SourceLength - Degree - 1];
            for (var i = 0; i < source.Length; i++)
                source[i] = ProjectiveControl.From(_controls[section.SourceStart + i]);
            var result = new ProjectiveControl[section.TargetLength - degree - 1];
            SplineDegreeElevation.TransformSection<ProjectiveControl, ProjectiveControl>(
                _knots.AsSpan(section.SourceStart, section.SourceLength), source,
                knots.AsSpan(section.TargetStart, section.TargetLength), result, bezier, carry, multiplied, Multiply);
            for (var i = 0; i < result.Length; i++)
                product[section.TargetStart + i] = result[i].ToPoint();
        }
        return new(degree, product, knots);

        ProjectiveControl Multiply(ReadOnlySpan<ProjectiveControl> controls, int targetDegree, int row, double a, double b)
        {
            var left = ScaledNumber.From(double.Lerp(start, end, (a - domainStart) / width));
            if (targetDegree == 0)
                return controls[0].Scale(left);
            var right = ScaledNumber.From(double.Lerp(start, end, (b - domainStart) / width));
            var fraction = row / (double)targetDegree;
            var first = controls[Math.Min(row, targetDegree - 1)];
            var second = controls[Math.Max(0, row - 1)];
            return first.Scale(left.Multiply(ScaledNumber.From(1 - fraction)))
                .Add(second.Scale(right.Multiply(ScaledNumber.From(fraction))));
        }
    }
}
