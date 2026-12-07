// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts MixedDefinition::patch and MixedDefinition::recertify in SolidCore's surface/procedural_blend/corner.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

internal sealed record MixedCornerDefinition3d(BSplineSurface ConvexRound, BSplineSurface ConcaveRound,
    PlanarSurface3d CommonPlane, ImmutableArray<MixedCornerRibbon> Ribbons, HomogeneousBSplineCurve RoundParameters,
    int RoundIndex, int TrimSide, int ConicSide, bool Transposed, double Tolerance)
{
    internal bool IsChamfer { get; init; }

    internal BSplineSurface BuildForm()
    {
        var surface = IsChamfer
            ? BSplineSurface.CreateChamferCoonsPatch(Ribbons[0].Boundary, Ribbons[1].Boundary, Ribbons[2].Boundary,
                Ribbons[3].Boundary, Tolerance)
            : BSplineSurface.CreateRationalCoonsPatch(Ribbons[0].CreateCoonsBoundary(), Ribbons[1].CreateCoonsBoundary(),
                Ribbons[2].CreateCoonsBoundary(), Ribbons[3].CreateCoonsBoundary());
        return Transposed ? surface.SwapUV() : surface;
    }

    internal void CertifySupports()
    {
        var round = RoundIndex == 0 ? ConvexRound : ConcaveRound;
        var boundary = Ribbons[TrimSide].Boundary;
        for (var t = 0; t <= 1; t++)
        {
            var uv = RoundParameters.Evaluate(t);
            if (!round.ActiveSurfaceBounds.Contains(new(uv.X, uv.Y)) ||
                !(round.Evaluate(uv.X, uv.Y).OffsetFrom(boundary.Evaluate(t)).Length <= Tolerance))
                throw new ArgumentException("The mixed corner trim endpoints must lie on their round.");
        }

        if (!CommonPlane.AxisU.TryNormalizeDirection(out var u) || !CommonPlane.AxisV.TryNormalizeDirection(out var v) ||
            !u.Cross(v).TryNormalizeDirection(out var normal))
            throw new ArgumentException("The mixed corner requires an affine common plane.");
        foreach (var control in Ribbons[ConicSide].Boundary.ControlPoints)
            if (control.Weight <= 0 || !control.TryGetCartesianPoint(out var point) ||
                !(Math.Abs(point.OffsetFrom(CommonPlane.Origin).Dot(normal)) <= Tolerance))
                throw new ArgumentException("The mixed corner conic must lie in its common plane.");
    }

    internal void CertifyForm(BSplineSurface form)
    {
        CertifySupports();
        if (!form.CertifyCornerNet(BuildForm(), Tolerance))
            throw new ArgumentException("The mixed corner surface does not match its patch rule.", nameof(form));
    }
}

internal sealed record MixedCornerFaceLabel(MixedCornerDefinition3d Definition) : IBrepFaceLabel;

internal sealed class MixedCornerSurface3d : ISurface3d
{
    private MixedCornerSurface3d(MixedCornerDefinition3d definition, BSplineSurface surface)
    {
        Definition = definition;
        Surface = surface;
    }

    internal MixedCornerDefinition3d Definition { get; }
    internal BSplineSurface Surface { get; }
    internal bool Transposed => Definition.Transposed;
    internal HomogeneousBSplineCurve RoundParameters => Definition.RoundParameters;

    internal static MixedCornerSurface3d BuildOriented(MixedCornerDefinition3d definition, Vector3d outward)
    {
        definition.CertifySupports();
        var surface = definition.BuildForm();
        var (_, u, v) = surface.EvaluateWithDerivatives(0, 0);
        return u.Cross(v).Dot(outward) < 0
            ? new(definition with { Transposed = !definition.Transposed }, surface.SwapUV())
            : new(definition, surface);
    }

    internal static MixedCornerSurface3d Rebuild(MixedCornerDefinition3d definition, BSplineSurface form)
    {
        definition.CertifyForm(form);
        return new(definition, form);
    }

    internal static MixedCornerSurface3d Rebuild(MixedCornerDefinition3d definition)
    {
        definition.CertifySupports();
        var form = definition.BuildForm();
        return new(definition, form);
    }

    public Point3d Evaluate(double u, double v) => Surface.Evaluate(u, v);

    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        Surface.EvaluateWithDerivatives(u, v);
}
