// Adapts the homogeneous control net in SolidCore's eval/surface.rs and eval/spline.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents a tensor-product B-spline with signed or zero homogeneous weights.</summary>
/// <remarks>Cartesian evaluation divides by the evaluated weight. A zero evaluated weight has no Cartesian projection.</remarks>
public sealed partial class HomogeneousBSplineSurface : ISurface3d
{
    private readonly HomogeneousPoint3d[] _controls;
    private readonly double[] _knotsU;
    private readonly double[] _knotsV;
    private readonly int _countV;

    /// <summary>Copies a homogeneous control net and its expanded knot vectors.</summary>
    /// <param name="degreeU">The nonnegative degree in U.</param>
    /// <param name="degreeV">The nonnegative degree in V.</param>
    /// <param name="controls">Finite numerator and weight pairs, with V varying fastest.</param>
    /// <param name="knotsU">The expanded, nondecreasing U knot vector.</param>
    /// <param name="knotsV">The expanded, nondecreasing V knot vector.</param>
    /// <exception cref="ArgumentException">The net dimensions, control values, or knot vectors are invalid.</exception>
    public HomogeneousBSplineSurface(int degreeU, int degreeV, ReadOnlySpan<HomogeneousPoint3d> controls,
        ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV)
    {
        var countU = ReadControlCount(degreeU, knotsU, nameof(knotsU));
        _countV = ReadControlCount(degreeV, knotsV, nameof(knotsV));
        if ((long)countU * _countV != controls.Length)
            throw new ArgumentException("The control grid dimensions must agree with the degrees and knots.", nameof(controls));
        foreach (var control in controls)
            if (!control.Numerator.IsFinite || !double.IsFinite(control.Weight))
                throw new ArgumentException("Homogeneous controls must be finite.", nameof(controls));

        DegreeU = degreeU;
        DegreeV = degreeV;
        _controls = controls.ToArray();
        _knotsU = knotsU.ToArray();
        _knotsV = knotsV.ToArray();
    }

    /// <summary>Interpolates four-dimensional homogeneous samples on a rectangular grid.</summary>
    /// <param name="samples">Finite numerator and weight pairs with V varying fastest.</param>
    /// <param name="parametersU">Finite strictly increasing U sample sites.</param>
    /// <param name="parametersV">Finite strictly increasing V sample sites.</param>
    /// <param name="degreeU">The positive degree in U, less than the number of U sites.</param>
    /// <param name="degreeV">The positive degree in V, less than the number of V sites.</param>
    /// <param name="knotsU">Expanded clamped knots in U. Empty uses averaged knots.</param>
    /// <param name="knotsV">Expanded clamped knots in V. Empty uses averaged knots.</param>
    /// <returns>A surface interpolating the samples before projection, including signed and zero weights.</returns>
    /// <exception cref="ArgumentException">The samples, degrees, sites, or knots are invalid.</exception>
    /// <exception cref="ArithmeticException">The interpolating net cannot be solved.</exception>
    public static HomogeneousBSplineSurface InterpolateGrid(ReadOnlySpan<HomogeneousPoint3d> samples,
        ReadOnlySpan<double> parametersU, ReadOnlySpan<double> parametersV, int degreeU, int degreeV,
        ReadOnlySpan<double> knotsU = default, ReadOnlySpan<double> knotsV = default) =>
        BSplineSurface.InterpolateHomogeneousGrid(samples, parametersU, parametersV, degreeU, degreeV, knotsU, knotsV);

    /// <summary>Computes common U and V sample parameters using the four homogeneous coordinates.</summary>
    /// <param name="samples">Finite numerator and weight pairs with V varying fastest.</param>
    /// <param name="countU">The number of samples in U.</param>
    /// <param name="countV">The number of samples in V.</param>
    /// <param name="parameterization">Uniform, chord-length, or centripetal spacing.</param>
    /// <returns>One normalized parameter per site in each direction.</returns>
    /// <remarks>Distances include weight differences. Signed and zero weights are valid.</remarks>
    /// <exception cref="ArgumentException">The grid or parameterization is invalid.</exception>
    /// <exception cref="ArithmeticException">One direction has no noncollapsed line for distance-based spacing.</exception>
    public static (double[] U, double[] V) GetGridInterpolationParameters(ReadOnlySpan<HomogeneousPoint3d> samples,
        int countU, int countV, SplineInterpolationParameterization parameterization = SplineInterpolationParameterization.ChordLength) =>
        BSplineSurface.GetHomogeneousGridParameters(samples, countU, countV, parameterization);

    /// <summary>Computes the sample parameters along one direction using the four homogeneous coordinates.</summary>
    /// <param name="samples">Finite numerator and weight pairs with V varying fastest.</param>
    /// <param name="countU">The number of samples in U.</param>
    /// <param name="countV">The number of samples in V.</param>
    /// <param name="axis">The direction to parameterize.</param>
    /// <param name="parameterization">Uniform, chord-length, or centripetal spacing.</param>
    /// <returns>Normalized sites. A collapsed direction has zero interior sites, and a single site is returned as one.</returns>
    /// <exception cref="ArgumentException">The grid, axis, or parameterization is invalid.</exception>
    public static double[] GetGridInterpolationParameters(ReadOnlySpan<HomogeneousPoint3d> samples,
        int countU, int countV, SurfaceParameterAxis axis,
        SplineInterpolationParameterization parameterization = SplineInterpolationParameterization.ChordLength) =>
        BSplineSurface.GetHomogeneousGridParameters(samples, countU, countV, axis, parameterization);

    /// <summary>Interpolates a rectangular grid at automatically selected homogeneous sample parameters.</summary>
    /// <param name="samples">Finite numerator and weight pairs with V varying fastest.</param>
    /// <param name="countU">The number of samples in U.</param>
    /// <param name="countV">The number of samples in V.</param>
    /// <param name="degreeU">The positive U degree, less than the U count.</param>
    /// <param name="degreeV">The positive V degree, less than the V count.</param>
    /// <param name="parameterization">Uniform, chord-length, or centripetal spacing.</param>
    /// <returns>The homogeneous interpolant on the unit parameter square.</returns>
    /// <exception cref="ArgumentException">The samples, degrees, or generated sites are invalid.</exception>
    /// <exception cref="ArithmeticException">The parameters or interpolating net cannot be computed.</exception>
    public static HomogeneousBSplineSurface InterpolateGrid(ReadOnlySpan<HomogeneousPoint3d> samples, int countU, int countV,
        int degreeU, int degreeV, SplineInterpolationParameterization parameterization = SplineInterpolationParameterization.ChordLength)
    {
        var (u, v) = GetGridInterpolationParameters(samples, countU, countV, parameterization);
        return InterpolateGrid(samples, u, v, degreeU, degreeV);
    }

    /// <summary>Gets the polynomial degree in U.</summary>
    public int DegreeU { get; }

    /// <summary>Gets the polynomial degree in V.</summary>
    public int DegreeV { get; }

    /// <summary>Gets the homogeneous controls with V varying fastest.</summary>
    public ReadOnlySpan<HomogeneousPoint3d> ControlPoints => _controls;

    /// <summary>Gets the expanded U knot vector.</summary>
    public ReadOnlySpan<double> KnotsU => _knotsU;

    /// <summary>Gets the expanded V knot vector.</summary>
    public ReadOnlySpan<double> KnotsV => _knotsV;

    /// <summary>Gets the closed active U domain.</summary>
    public (double Start, double End) DomainU => (_knotsU[DegreeU], _knotsU[_knotsU.Length - DegreeU - 1]);

    /// <summary>Gets the closed active V domain.</summary>
    public (double Start, double End) DomainV => (_knotsV[DegreeV], _knotsV[_countV]);

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite or outside its active domain.</exception>
    /// <exception cref="ArithmeticException">The weight is zero or the projection is outside the finite range.</exception>
    public Point3d Evaluate(double u, double v) => EvaluatePointOnSpan(u, v, SplineKnotSide.Right, SplineKnotSide.Right);

    /// <summary>Evaluates the numerator and weight before Cartesian projection.</summary>
    /// <param name="u">A finite parameter in the U domain.</param>
    /// <param name="v">A finite parameter in the V domain.</param>
    /// <returns>The four homogeneous coordinates, including a zero weight when it occurs.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite or outside its active domain.</exception>
    /// <exception cref="ArithmeticException">A homogeneous coordinate is outside the finite range.</exception>
    public HomogeneousPoint3d EvaluateHomogeneous(double u, double v) =>
        EvaluateHomogeneous(u, v, SplineKnotSide.Right, SplineKnotSide.Right);

    /// <summary>Evaluates the four homogeneous coordinates from the chosen limits at interior knots.</summary>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or knot side is invalid.</exception>
    /// <exception cref="ArithmeticException">A homogeneous coordinate is outside the finite range.</exception>
    public HomogeneousPoint3d EvaluateHomogeneous(double u, double v, SplineKnotSide sideU, SplineKnotSide sideV)
    {
        Span<ScaledNumber> values = stackalloc ScaledNumber[4];
        EvaluateControls(u, v, sideU, sideV, 0, values);
        var numerator = new Vector3d(values[0].ToDouble(), values[1].ToDouble(), values[2].ToDouble());
        var weight = values[3].ToDouble();
        if (!numerator.IsFinite || !double.IsFinite(weight))
            throw new ArithmeticException("The homogeneous surface value is outside the finite range.");
        return new(numerator, weight);
    }

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite or outside its active domain.</exception>
    /// <exception cref="ArithmeticException">The weight is zero or a projected value is outside the finite range.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        EvaluateWithDerivatives(u, v, SplineKnotSide.Right, SplineKnotSide.Right);

    /// <summary>Evaluates the point and first partials from the chosen side of each knot.</summary>
    /// <param name="u">A finite parameter in the U domain.</param>
    /// <param name="v">A finite parameter in the V domain.</param>
    /// <param name="sideU">The span on either side of an interior U knot.</param>
    /// <param name="sideV">The span on either side of an interior V knot.</param>
    /// <returns>The point and first partials. Endpoints use their in-domain spans.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is outside its active domain or a knot side is invalid.</exception>
    /// <exception cref="ArithmeticException">The weight is zero or a projected value is outside the finite range.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(
        double u, double v, SplineKnotSide sideU, SplineKnotSide sideV)
    {
        Span<ScaledNumber> terms = stackalloc ScaledNumber[12];
        EvaluateControls(u, v, sideU, sideV, 1, terms);
        return (Project(terms), ProjectPartial(terms, terms[4..8]), ProjectPartial(terms, terms[8..12]));
    }

    /// <summary>Evaluates the point and all first and second Cartesian partials.</summary>
    /// <param name="u">A finite parameter in the U domain.</param>
    /// <param name="v">A finite parameter in the V domain.</param>
    /// <param name="sideU">The span at an interior U knot.</param>
    /// <param name="sideV">The span at an interior V knot.</param>
    /// <returns>The point and partials. Endpoints use the in-domain limits.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The weight is zero or a projected value is outside the finite range.</exception>
    public SurfaceDerivatives3d EvaluateJet(double u, double v,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        Span<ScaledNumber> terms = stackalloc ScaledNumber[24];
        EvaluateControls(u, v, sideU, sideV, 2, terms);
        var point = Project(terms);
        var du = terms[4..8];
        var dv = terms[8..12];
        return new(point, ProjectPartial(terms, du), ProjectPartial(terms, dv),
            ProjectSecond(terms, terms[12..16], du, du, mixed: false),
            ProjectSecond(terms, terms[16..20], du, dv, mixed: true),
            ProjectSecond(terms, terms[20..24], dv, dv, mixed: false));
    }

    private void EvaluateControls(double u, double v, SplineKnotSide sideU, SplineKnotSide sideV,
        int order, Span<ScaledNumber> terms)
    {
        if (sideU is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(sideU));
        if (sideV is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(sideV));
        var uDomain = DomainU;
        var vDomain = DomainV;
        if (!(uDomain.Start <= u && u <= uDomain.End))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!(vDomain.Start <= v && v <= vDomain.End))
            throw new ArgumentOutOfRangeException(nameof(v));

        var spanU = SplineBasis.FindSpan(_knotsU, DegreeU, u, sideU);
        var spanV = SplineBasis.FindSpan(_knotsV, DegreeV, v, sideV);
        var sizeU = DegreeU + 1;
        var sizeV = DegreeV + 1;
        var scratchLength = (order + 1) * ((long)sizeU + sizeV);
        if (scratchLength > Array.MaxLength)
            throw new ArithmeticException("The basis workspace exceeds the supported array size.");
        Span<ScaledNumber> scratch = scratchLength <= 128
            ? stackalloc ScaledNumber[(int)scratchLength]
            : new ScaledNumber[(int)scratchLength];
        var basisU = scratch[..((order + 1) * sizeU)];
        var basisV = scratch[basisU.Length..];
        SplineBasis.EvaluateTaylor(_knotsU, DegreeU, spanU, u, order, basisU);
        SplineBasis.EvaluateTaylor(_knotsV, DegreeV, spanV, v, order, basisV);

        terms.Clear();
        var first = (spanU - DegreeU) * _countV + spanV - DegreeV;
        Span<ScaledNumber> control = stackalloc ScaledNumber[4];
        for (var row = 0; row < sizeU; row++)
        {
            for (var column = 0; column < sizeV; column++)
            {
                var point = _controls[first + row * _countV + column];
                control[0] = ScaledNumber.From(point.Numerator.X);
                control[1] = ScaledNumber.From(point.Numerator.Y);
                control[2] = ScaledNumber.From(point.Numerator.Z);
                control[3] = ScaledNumber.From(point.Weight);
                Accumulate(terms[..4], control, basisU[row].Multiply(basisV[column]));
                if (order != 0)
                {
                    Accumulate(terms[4..8], control, basisU[sizeU + row].Multiply(basisV[column]));
                    Accumulate(terms[8..12], control, basisU[row].Multiply(basisV[sizeV + column]));
                }
                if (order == 2)
                {
                    Accumulate(terms[12..16], control, basisU[2 * sizeU + row].Multiply(basisV[column]));
                    Accumulate(terms[16..20], control, basisU[sizeU + row].Multiply(basisV[sizeV + column]));
                    Accumulate(terms[20..24], control, basisU[row].Multiply(basisV[2 * sizeV + column]));
                }
            }
        }
    }

    private static void Accumulate(Span<ScaledNumber> values, ReadOnlySpan<ScaledNumber> control, ScaledNumber coefficient)
    {
        if (coefficient.IsZero)
            return;
        for (var axis = 0; axis < values.Length; axis++)
            values[axis] = values[axis].Add(control[axis].Multiply(coefficient));
    }

    private static Point3d Project(ReadOnlySpan<ScaledNumber> values)
    {
        var weight = values[3];
        if (weight.IsZero)
            throw new ArithmeticException("The surface has zero evaluated weight at these parameters.");
        var position = new Point3d(values[0].Divide(weight).ToDouble(), values[1].Divide(weight).ToDouble(),
            values[2].Divide(weight).ToDouble());
        if (!position.IsFinite)
            throw new ArithmeticException("The projected surface point is outside the finite range.");
        return position;
    }

    private static Vector3d ProjectPartial(ReadOnlySpan<ScaledNumber> values, ReadOnlySpan<ScaledNumber> partial)
    {
        var direction = new Vector3d(ProjectPartialValue(values, partial, 0).ToDouble(),
            ProjectPartialValue(values, partial, 1).ToDouble(), ProjectPartialValue(values, partial, 2).ToDouble());
        if (!direction.IsFinite)
            throw new ArithmeticException("A projected surface partial is outside the finite range.");
        return direction;
    }

    private static ScaledNumber ProjectPartialValue(ReadOnlySpan<ScaledNumber> values, ReadOnlySpan<ScaledNumber> partial, int axis) =>
        ScaledNumber.DifferenceOfProducts(partial[axis], values[3], values[axis], partial[3]).Divide(values[3].Multiply(values[3]));

    private static Vector3d ProjectSecond(ReadOnlySpan<ScaledNumber> values, ReadOnlySpan<ScaledNumber> second,
        ReadOnlySpan<ScaledNumber> first, ReadOnlySpan<ScaledNumber> other, bool mixed)
    {
        Span<double> projected = stackalloc double[3];
        var weight = values[3];
        for (var axis = 0; axis < 3; axis++)
        {
            var term = ScaledNumber.DifferenceOfProducts(second[axis], weight, values[axis], second[3]).Divide(weight)
                .Subtract(ProjectPartialValue(values, first, axis).Multiply(other[3]));
            if (mixed)
                term = term.Subtract(ProjectPartialValue(values, other, axis).Multiply(first[3]));
            // The diagonal Taylor coefficient is half the corresponding second partial.
            else
                term = term.Multiply(ScaledNumber.From(2));
            projected[axis] = term.Divide(weight).ToDouble();
        }
        var direction = new Vector3d(projected[0], projected[1], projected[2]);
        if (!direction.IsFinite)
            throw new ArithmeticException("A projected surface partial is outside the finite range.");
        return direction;
    }

    private static int ReadControlCount(int degree, ReadOnlySpan<double> knots, string parameterName)
    {
        if (degree < 0 || knots.Length < 2L * degree + 2)
            throw new ArgumentException("The expanded knot count must support the given degree.", parameterName);
        var count = knots.Length - degree - 1;
        SplineBasis.ValidateKnots(knots, degree, count, parameterName, requireClamped: false, allowBreaks: true);
        return count;
    }
}
