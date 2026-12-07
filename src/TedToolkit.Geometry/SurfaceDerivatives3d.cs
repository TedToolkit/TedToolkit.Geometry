namespace TedToolkit.Geometry;

/// <summary>A surface point and its first and second Cartesian partial derivatives.</summary>
/// <param name="Position">The evaluated point.</param>
/// <param name="DerivativeU">The first U partial.</param>
/// <param name="DerivativeV">The first V partial.</param>
/// <param name="DerivativeUU">The second U partial.</param>
/// <param name="DerivativeUV">The mixed second partial.</param>
/// <param name="DerivativeVV">The second V partial.</param>
public readonly partial record struct SurfaceDerivatives3d(
    Point3d Position, Vector3d DerivativeU, Vector3d DerivativeV,
    Vector3d DerivativeUU, Vector3d DerivativeUV, Vector3d DerivativeVV)
{
    /// <summary>Calculates the oriented curvature and principal frame from the partial derivatives.</summary>
    /// <param name="curvature">The curvature and fundamental forms, or the default value on failure.</param>
    /// <param name="limitingNormal">An optional finite normal used to restore a single vanishing tangent.</param>
    /// <returns>Whether the derivatives or their recovered directions define a frame and all outputs are finite.</returns>
    public bool TryGetCurvature(out SurfaceCurvature3d curvature, Vector3d? limitingNormal = null)
    {
        curvature = default;
        return TryGetCurvatureEvaluation(limitingNormal, out var evaluation) && evaluation.TryGetCurvature(out curvature);
    }

    /// <summary>Calculates the normal-section curvature in the tangent projection of a direction.</summary>
    /// <param name="direction">A finite nonzero spatial direction.</param>
    /// <param name="section">The tangent direction, signed curvature, and surface normal, or the default value on failure.</param>
    /// <param name="limitingNormal">An optional finite normal used to restore a single vanishing tangent.</param>
    /// <returns>Whether the tangent section and its finite curvature could be computed.</returns>
    public bool TryGetNormalSection(Vector3d direction, out SurfaceNormalSection3d section, Vector3d? limitingNormal = null)
    {
        section = default;
        return TryGetCurvatureEvaluation(limitingNormal, out var evaluation) && evaluation.TryGetNormalSection(direction, out section);
    }

    /// <summary>Applies the second fundamental form to two spatial vectors projected onto the tangent plane.</summary>
    /// <param name="first">The first finite spatial vector. Its projected magnitude contributes to the result.</param>
    /// <param name="second">The second finite spatial vector. Its projected magnitude contributes to the result.</param>
    /// <param name="curvature">The bilinear value with respect to the U × V normal, or zero on failure.</param>
    /// <returns>True when the tangent frame is regular and the bilinear value is finite.</returns>
    public bool TryGetSecondFundamentalFormValue(Vector3d first, Vector3d second, out double curvature)
    {
        curvature = 0;
        if (!first.IsFinite || !second.IsFinite || !TryGetCurvatureEvaluation(null, out var evaluation))
            return false;
        var u = ScaledVector3d.From(DerivativeU);
        var v = ScaledVector3d.From(DerivativeV);
        var tangentScale = u.Length.Multiply(v.Length);
        if (u.Cross(v).Length.MagnitudeWithin(tangentScale.Multiply(ScaledNumber.From(1e-8))))
            return false;
        var a = ScaledVector3d.From(first);
        var b = ScaledVector3d.From(second);
        var maximum = ScaledVector3d.From(evaluation.MaximumDirection);
        var minimum = ScaledVector3d.From(evaluation.MinimumDirection);
        var value = evaluation.MaximumCurvature.Multiply(a.Dot(maximum)).Multiply(b.Dot(maximum))
            .Add(evaluation.MinimumCurvature.Multiply(a.Dot(minimum)).Multiply(b.Dot(minimum))).ToDouble();
        if (!double.IsFinite(value))
            return false;
        curvature = value;
        return true;
    }

    private bool TryGetCurvatureEvaluation(Vector3d? limitingNormal, out SurfaceCurvatureEvaluation evaluation)
    {
        evaluation = default;
        if (!Position.IsFinite || !DerivativeU.IsFinite || !DerivativeV.IsFinite ||
            !DerivativeUU.IsFinite || !DerivativeUV.IsFinite || !DerivativeVV.IsFinite ||
            limitingNormal is { IsFinite: false })
            return false;

        return SurfaceCurvatureEvaluation.TryCreate(ScaledVector3d.From(DerivativeU), ScaledVector3d.From(DerivativeV),
            ScaledVector3d.From(DerivativeUU), ScaledVector3d.From(DerivativeUV), ScaledVector3d.From(DerivativeVV),
            limitingNormal, out evaluation);
    }
}

/// <summary>The coefficients of a symmetric quadratic form in U and V coordinates.</summary>
/// <param name="UU">The coefficient of the squared U component.</param>
/// <param name="UV">Half the coefficient of the product of U and V components.</param>
/// <param name="VV">The coefficient of the squared V component.</param>
public readonly record struct SurfaceQuadraticForm(double UU, double UV, double VV);

/// <summary>The fundamental forms and signed principal curvatures of a surface evaluation.</summary>
/// <param name="Normal">The oriented unit surface normal.</param>
/// <param name="FirstFundamentalForm">The metric coefficients E, F, and G in the parameter basis.</param>
/// <param name="SecondFundamentalForm">The second form coefficients L, M, and N, measured along the normal.</param>
/// <param name="GaussianCurvature">The product of the principal curvatures.</param>
/// <param name="MeanCurvature">The signed arithmetic mean of the principal curvatures.</param>
/// <param name="MaximumPrincipalCurvature">The algebraically larger principal curvature.</param>
/// <param name="MinimumPrincipalCurvature">The algebraically smaller principal curvature.</param>
/// <param name="MaximumPrincipalDirection">The unit tangent paired with the larger curvature.</param>
/// <param name="MinimumPrincipalDirection">The unit tangent paired with the smaller curvature.</param>
/// <remarks>The two directions form a right-handed frame with the normal. Equal curvatures allow any orthonormal tangent frame.</remarks>
public readonly record struct SurfaceCurvature3d(
    Vector3d Normal, SurfaceQuadraticForm FirstFundamentalForm, SurfaceQuadraticForm SecondFundamentalForm,
    double GaussianCurvature, double MeanCurvature, double MaximumPrincipalCurvature, double MinimumPrincipalCurvature,
    Vector3d MaximumPrincipalDirection, Vector3d MinimumPrincipalDirection);

/// <summary>A normal section of a surface with its signed curvature.</summary>
/// <param name="Normal">The oriented unit surface normal.</param>
/// <param name="Tangent">The unit tangent along the projected section direction.</param>
/// <param name="Curvature">The normal curvature, positive when the section bends toward the normal.</param>
public readonly record struct SurfaceNormalSection3d(Vector3d Normal, Vector3d Tangent, double Curvature);
