// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the STEP-chart wrapper in surface/surface/p1.rs.

namespace TedToolkit.Geometry.Convert;

/// <summary>Uses the STEP parameterization of a surface stored in a legacy database.</summary>
public sealed class LegacyStepSurface : ISurface3d
{
    private readonly ISurface3d _evaluationBasis;
    private readonly Bounds2d _basisDomain;

    internal LegacyStepSurface(ISurface3d basis, Bounds2d basisDomain)
    {
        Basis = basis;
        _basisDomain = basisDomain;
        Domain = basis switch
        {
            LegacyPlanarSurface plane => plane.AnalyticDomain,
            LegacyExtrusionSurface extrusion => extrusion.AnalyticDomain,
            LegacyRevolutionSurface revolution => revolution.StepDomain,
            _ => basisDomain,
        };
        while (basis is CurveBoundedSurface3d bounded)
            basis = bounded.BasisSurface;
        _evaluationBasis = basis;
    }

    /// <summary>Gets the original archived surface.</summary>
    public ISurface3d Basis { get; }

    /// <summary>Gets the STEP chart returned by the record.</summary>
    public Bounds2d Domain { get; }

    /// <inheritdoc/>
    public Point3d Evaluate(double u, double v) => _evaluationBasis switch
    {
        LegacyExtrusionSurface extrusion => extrusion.EvaluateStepPoint(new(u, v)),
        LegacyRevolutionSurface revolution => revolution.EvaluateStepPoint(new(u, v)),
        _ => LegacySurfaceEvaluation.EvaluatePoint(_evaluationBasis, new(u, v), _basisDomain),
    };

    /// <inheritdoc/>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v)
    {
        if (_evaluationBasis is not (LegacyExtrusionSurface or LegacyRevolutionSurface))
            return LegacySurfaceEvaluation.EvaluateFirst(_evaluationBasis, new(u, v), _basisDomain, SplineKnotSide.Right);
        var jet = EvaluateJet(new(u, v), SplineKnotSide.Right);
        return (jet.Position, jet.DerivativeU, jet.DerivativeV);
    }

    internal SurfaceDerivatives3d EvaluateJet(Point2d uv, SplineKnotSide side) => _evaluationBasis switch
    {
        LegacyExtrusionSurface extrusion => extrusion.EvaluateStepJet(uv),
        LegacyRevolutionSurface revolution => revolution.EvaluateStep(uv.X, uv.Y),
        _ => LegacySurfaceEvaluation.EvaluateJet(_evaluationBasis, uv, _basisDomain, side),
    };
}
