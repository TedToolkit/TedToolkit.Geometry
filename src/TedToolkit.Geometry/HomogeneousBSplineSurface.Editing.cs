// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the four-coordinate surface operations in SolidCore's srf_tool and srf_nurb modules.

using ProjectiveControl = TedToolkit.Geometry.HomogeneousBSplineCurve.ProjectiveControl;

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineSurface
{
    /// <summary>Inserts knots along one axis while retaining the entire homogeneous surface.</summary>
    /// <param name="axis">The parameter direction to refine.</param>
    /// <param name="insertions">Interior parameters in any order, with repetitions allowed up to degree plus one.</param>
    /// <exception cref="ArgumentException">The parameters or resulting grid are invalid.</exception>
    /// <exception cref="ArithmeticException">A control is outside the finite range.</exception>
    public HomogeneousBSplineSurface InsertKnots(SurfaceParameterAxis axis, ReadOnlySpan<double> insertions)
    {
        var alongU = IsAlongU(axis);
        if (insertions.IsEmpty)
            return this;
        var domain = alongU ? DomainU : DomainV;
        foreach (var knot in insertions)
            if (!(domain.Start < knot && knot < domain.End))
                throw new ArgumentException("Every insertion must lie strictly inside the selected domain.", nameof(insertions));
        var count = alongU ? _countV : _controls.Length / _countV;
        if (insertions.Length > (Array.MaxLength - _controls.Length) / count)
            throw new ArgumentException("The refined control grid exceeds array capacity.", nameof(insertions));

        var values = insertions.ToArray();
        Array.Sort(values);
        var degree = alongU ? DegreeU : DegreeV;
        SplineKnots.ValidateCurveInsertions(alongU ? _knotsU : _knotsV, degree, values, degree + 1, nameof(insertions));
        return EditHomogeneousLines(alongU, line => (line.Refine(values, degree + 1, nameof(insertions)), null)).First;
    }

    /// <summary>Splits the surface at an interior parameter on the selected axis.</summary>
    /// <param name="axis">The split direction.</param>
    /// <param name="parameter">A finite parameter strictly inside the active domain.</param>
    /// <param name="snapTolerance">The optional nonnegative distance to snap to an existing knot.</param>
    /// <returns>The lower and upper pieces in increasing parameter order.</returns>
    /// <remarks>The two limits at a full-multiplicity break retain their independent controls.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The axis, parameter or snap distance is invalid.</exception>
    public (HomogeneousBSplineSurface Lower, HomogeneousBSplineSurface Upper) Split(SurfaceParameterAxis axis,
        double parameter, double snapTolerance = 0)
    {
        var (first, second) = EditHomogeneousLines(IsAlongU(axis), line => line.Split(parameter, snapTolerance));
        return (first, second!);
    }

    /// <summary>Extracts a clamped rectangular patch without changing its UV parameterization.</summary>
    /// <param name="domain">A rectangle of positive width and height inside the active chart.</param>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle is invalid or outside the active chart.</exception>
    /// <exception cref="ArithmeticException">A boundary control is outside the finite range.</exception>
    public HomogeneousBSplineSurface Extract(Bounds2d domain)
    {
        if (!(DomainU.Start <= domain.Min.X && domain.Min.X < domain.Max.X && domain.Max.X <= DomainU.End &&
              DomainV.Start <= domain.Min.Y && domain.Min.Y < domain.Max.Y && domain.Max.Y <= DomainV.End))
            throw new ArgumentOutOfRangeException(nameof(domain));
        return ExtractHomogeneousAxis(alongU: true, domain.U).ExtractHomogeneousAxis(alongU: false, domain.V);
    }

    /// <summary>Raises the degree of one axis while preserving the homogeneous surface.</summary>
    /// <param name="axis">The parameter direction to elevate.</param>
    /// <param name="targetDegree">The new polynomial degree, at least the current degree.</param>
    /// <remarks>Elevation clamps the ends of the selected active axis. Full breaks keep both boundary nets.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The axis, degree or output capacity is invalid.</exception>
    /// <exception cref="ArithmeticException">A control is outside the finite range.</exception>
    public HomogeneousBSplineSurface ElevateDegree(SurfaceParameterAxis axis, int targetDegree)
    {
        var alongU = IsAlongU(axis);
        var degree = alongU ? DegreeU : DegreeV;
        ArgumentOutOfRangeException.ThrowIfLessThan(targetDegree, degree);
        if (targetDegree == degree)
            return this;
        var knots = alongU ? _knotsU : _knotsV;
        BSplineSurface.ValidateElevationCapacity(knots.AsSpan(degree, knots.Length - 2 * degree), degree, targetDegree,
            alongU ? _countV : _controls.Length / _countV);
        return EditHomogeneousLines(alongU, line => (line.ElevateDegree(targetDegree), null)).First;
    }

    /// <summary>Extracts a homogeneous isocurve by fixing one surface parameter.</summary>
    /// <param name="fixedAxis">The parameter held constant.</param>
    /// <param name="parameter">A finite parameter inside the closed fixed domain.</param>
    /// <param name="side">The limit at a knot in the fixed direction.</param>
    /// <exception cref="ArgumentOutOfRangeException">The axis, parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">An isocurve control is outside the finite range.</exception>
    public HomogeneousBSplineCurve CreateIsoCurve(SurfaceParameterAxis fixedAxis, double parameter,
        SplineKnotSide side = SplineKnotSide.Right)
    {
        var fixedU = IsAlongU(fixedAxis);
        var fixedDegree = fixedU ? DegreeU : DegreeV;
        var fixedKnots = fixedU ? _knotsU : _knotsV;
        var domain = fixedU ? DomainU : DomainV;
        if (!(domain.Start <= parameter && parameter <= domain.End))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not SplineKnotSide.Left and not SplineKnotSide.Right)
            throw new ArgumentOutOfRangeException(nameof(side));

        var span = SplineBasis.FindSpan(fixedKnots, fixedDegree, parameter, side);
        var first = span - fixedDegree;
        var width = fixedDegree + 1;
        Span<ScaledNumber> basis = width <= 64 ? stackalloc ScaledNumber[width] : new ScaledNumber[width];
        SplineBasis.EvaluateTaylor(fixedKnots, fixedDegree, span, parameter, 0, basis);

        var controls = new HomogeneousPoint3d[fixedU ? _countV : _controls.Length / _countV];
        for (var i = 0; i < controls.Length; i++)
        {
            var control = default(ProjectiveControl);
            for (var j = 0; j < width; j++)
            {
                var index = fixedU ? (first + j) * _countV + i : i * _countV + first + j;
                control = control.Add(ProjectiveControl.From(_controls[index]).Scale(basis[j]));
            }
            controls[i] = control.ToPoint();
        }
        return fixedU ? new(DegreeV, controls, _knotsV) : new(DegreeU, controls, _knotsU);
    }

    private static bool IsAlongU(SurfaceParameterAxis axis) => axis switch
    {
        SurfaceParameterAxis.U => true,
        SurfaceParameterAxis.V => false,
        _ => throw new ArgumentOutOfRangeException(nameof(axis)),
    };

    private HomogeneousBSplineSurface ExtractHomogeneousAxis(bool alongU, ParameterInterval range)
    {
        var knots = alongU ? _knotsU : _knotsV;
        return knots[0] == range.Min && knots[^1] == range.Max ? this
            : EditHomogeneousLines(alongU, line => (line.Extract(range), null)).First;
    }

    private (HomogeneousBSplineSurface First, HomogeneousBSplineSurface? Second) EditHomogeneousLines(bool alongU,
        Func<HomogeneousBSplineCurve, (HomogeneousBSplineCurve First, HomogeneousBSplineCurve? Second)> edit)
    {
        var rows = alongU ? _countV : _controls.Length / _countV;
        var width = _controls.Length / rows;
        var controls = new HomogeneousPoint3d[width];
        var knots = alongU ? _knotsU : _knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        EditedHomogeneousAxis? first = null;
        EditedHomogeneousAxis? second = null;
        for (var row = 0; row < rows; row++)
        {
            for (var i = 0; i < width; i++)
                controls[i] = _controls[alongU ? i * rows + row : row * width + i];
            var (primary, other) = edit(new(degree, controls, knots));
            first ??= new(primary, rows, alongU);
            first.WriteLine(row, primary);
            if (other is not null)
            {
                second ??= new(other, rows, alongU);
                second.WriteLine(row, other);
            }
        }
        return (first!.Build(this), second?.Build(this));
    }

    private sealed class EditedHomogeneousAxis(HomogeneousBSplineCurve line, int rows, bool alongU)
    {
        private readonly int _degree = line.Degree;
        private readonly double[] _knots = line.Knots.ToArray();
        private readonly HomogeneousPoint3d[] _net = new HomogeneousPoint3d[checked(rows * line.ControlPoints.Length)];

        public void WriteLine(int row, HomogeneousBSplineCurve curve)
        {
            var controls = curve.ControlPoints;
            for (var i = 0; i < controls.Length; i++)
                _net[alongU ? i * rows + row : row * controls.Length + i] = controls[i];
        }

        public HomogeneousBSplineSurface Build(HomogeneousBSplineSurface surface) => alongU
            ? new(_degree, surface.DegreeV, _net, _knots, surface._knotsV)
            : new(surface.DegreeU, _degree, _net, surface._knotsU, _knots);
    }
}
