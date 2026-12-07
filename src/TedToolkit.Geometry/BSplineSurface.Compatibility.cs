// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts make_compatible and make_compatible_uv in SolidCore's nurbs/srf_tool/p3.rs and p4.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Gives the surfaces common U and V bases, degrees, and rational form.</summary>
    /// <param name="surfaces">One or more surfaces, in the desired output order.</param>
    /// <param name="knotTolerance">The finite nonnegative knot merge distance. Zero retains every distinct knot.</param>
    /// <returns>The compatible surfaces. An axis whose input domains differ is mapped to [0, 1].</returns>
    /// <remarks>Nearby knots can move to their average, which can change the shape. A polynomial surface receives unit
    /// weights if any input is rational. Each axis uses the highest input degree.</remarks>
    /// <exception cref="ArgumentException">The surface set is empty or contains a null surface.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid or an elevated grid exceeds array capacity.</exception>
    /// <exception cref="ArithmeticException">A knot map or an edited control cannot be represented.</exception>
    public static BSplineSurface[] MakeCompatible(ReadOnlySpan<BSplineSurface> surfaces, double knotTolerance = 1e-8) =>
        MakeCompatible(surfaces, alignU: true, alignV: true, knotTolerance);

    /// <summary>Gives the surfaces a common basis along the selected axis and common degrees and rational form.</summary>
    /// <param name="surfaces">One or more surfaces, in the desired output order.</param>
    /// <param name="axis">The axis on which to align knots.</param>
    /// <param name="knotTolerance">The finite nonnegative knot merge distance. Zero retains every distinct knot.</param>
    /// <returns>The compatible surfaces. If the selected domains differ, the selected axis maps to [0, 1]
    /// and the other axis maps to the first surface's domain.</returns>
    /// <remarks>Both degrees are elevated as needed. Nearby knots on the selected axis can move to their average.
    /// A polynomial surface receives unit weights if any input is rational.</remarks>
    /// <exception cref="ArgumentException">The surface set is empty or contains a null surface.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The axis or tolerance is invalid or an elevated grid exceeds array capacity.</exception>
    /// <exception cref="ArithmeticException">A knot map or an edited control cannot be represented.</exception>
    public static BSplineSurface[] MakeCompatible(ReadOnlySpan<BSplineSurface> surfaces, SurfaceParameterAxis axis,
        double knotTolerance = 1e-8) => axis switch
        {
            SurfaceParameterAxis.U => MakeCompatible(surfaces, alignU: true, alignV: false, knotTolerance),
            SurfaceParameterAxis.V => MakeCompatible(surfaces, alignU: false, alignV: true, knotTolerance),
            _ => throw new ArgumentOutOfRangeException(nameof(axis)),
        };

    private static BSplineSurface[] MakeCompatible(ReadOnlySpan<BSplineSurface> surfaces, bool alignU, bool alignV, double knotTolerance)
    {
        if (surfaces.IsEmpty)
            throw new ArgumentException("Provide at least one surface.", nameof(surfaces));
        if (!double.IsFinite(knotTolerance) || knotTolerance < 0)
            throw new ArgumentOutOfRangeException(nameof(knotTolerance));

        var first = surfaces[0] ?? throw new ArgumentException("Every surface must be non-null.", nameof(surfaces));
        var degreeU = first.DegreeU;
        var degreeV = first.DegreeV;
        var normalizeU = false;
        var normalizeV = false;
        var rational = false;
        foreach (var surface in surfaces)
        {
            if (surface is null)
                throw new ArgumentException("Every surface must be non-null.", nameof(surfaces));
            degreeU = Math.Max(degreeU, surface.DegreeU);
            degreeV = Math.Max(degreeV, surface.DegreeV);
            normalizeU |= alignU && surface.DomainU != first.DomainU;
            normalizeV |= alignV && surface.DomainV != first.DomainV;
            rational |= surface._weights.Length != 0;
        }

        var u = normalizeU ? (0d, 1d) : first.DomainU;
        var v = normalizeV ? (0d, 1d) : first.DomainV;
        var sharedDomain = new Bounds2d(u.Item1, v.Item1, u.Item2, v.Item2);
        var result = new BSplineSurface[surfaces.Length];
        for (var i = 0; i < result.Length; i++)
        {
            var surface = surfaces[i];
            if (alignU)
                surface = surface.ExtractAxis(alongU: true, surface.ActiveSurfaceBounds.U);
            if (alignV)
                surface = surface.ExtractAxis(alongU: false, surface.ActiveSurfaceBounds.V);
            if (normalizeU || normalizeV)
                surface = surface.Reparameterize(sharedDomain);
            result[i] = surface.ElevateDegreeU(degreeU).ElevateDegreeV(degreeV);
        }

        if (alignU)
            AlignSurfaceBases(result, alongU: true, degreeU, knotTolerance);
        if (alignV)
            AlignSurfaceBases(result, alongU: false, degreeV, knotTolerance);
        if (rational)
        {
            for (var i = 0; i < result.Length; i++)
            {
                var surface = result[i];
                if (surface._weights.Length != 0)
                    continue;
                var weights = new double[surface._controlPoints.Length];
                Array.Fill(weights, 1);
                result[i] = CreateUnclamped(degreeU, degreeV, surface._controlPoints, surface._knotsU, surface._knotsV, weights);
            }
        }
        return result;
    }

    private static void AlignSurfaceBases(BSplineSurface[] patches, bool alongU, int degree, double knotTolerance = 1e-8)
    {
        var lines = new BSplineCurve[patches.Length];
        for (var i = 0; i < patches.Length; i++)
            lines[i] = alongU ? patches[i].CreateIsoCurveAtV(patches[i].DomainV.Start) :
                patches[i].CreateIsoCurveAtU(patches[i].DomainU.Start);
        var (knots, edits) = BSplineCurve.PlanKnotAlignment(lines, degree, knotTolerance);
        for (var i = 0; i < patches.Length; i++)
            patches[i] = patches[i].ApplySurfaceKnotAlignment(alongU, edits[i], knots);
    }

    private BSplineSurface ApplySurfaceKnotAlignment(bool alongU, BSplineCurve.KnotAlignment edit, double[] knots)
    {
        if (edit.Snapped is null && edit.Insertions.Count == 0 && edit.Breaks.Count == 0)
            return this;
        return EditControlLines(alongU,
            line => (line.ApplyKnotAlignment(edit, knots, rational: false, nameof(knots)), null)).First!;
    }
}
