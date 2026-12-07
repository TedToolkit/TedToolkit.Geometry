// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts create_faces_from_surface and split_pole_lines in topology/brep/p8.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Builds sheet faces over the natural bounds of a spline surface.</summary>
    /// <param name="surface">The bounded spline whose original chart the faces retain.</param>
    /// <param name="continuity">The highest knot continuity at which to divide the surface.</param>
    /// <param name="modelTolerance">The positive model distance for identifying a collapsed boundary and sharing adjacent trims.</param>
    /// <param name="cancellationToken">Cancels partitioning, edge construction, and topology assembly.</param>
    /// <returns>A sheet whose faces share adjacent edges and whose collapsed trims name their singular vertices.</returns>
    /// <remarks>After dividing at low-continuity knots, each patch is divided at its interior pole lines.
    /// A pole line is an isocurve whose controls lie within tolerance of one point. Matching periodic boundaries share their edges.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or continuity level is invalid.</exception>
    /// <exception cref="ArithmeticException">The surface partitions or their topology cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static Brep CreateSurfaceFaces(BSplineSurface surface, SurfaceContinuityLevel continuity = SurfaceContinuityLevel.G1,
        double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!(modelTolerance > 0 && double.IsFinite(modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        cancellationToken.ThrowIfCancellationRequested();
        var (u, v) = ReadNaturalFaceBreaks(surface, continuity);
        var (patches, _) = PartitionNaturalFaces(surface, u, v, modelTolerance, cancellationToken);
        return BuildNaturalSurfaceSheet(surface, patches, modelTolerance, cancellationToken);
    }

    private static Brep BuildNaturalSurfaceSheet(BSplineSurface surface, BSplineSurface[] patches,
        double modelTolerance, CancellationToken cancellationToken)
    {
        var boundary = new SolidBoundary(modelTolerance);
        AddNaturalSurfacePatches(boundary, surface, patches, modelTolerance, cancellationToken);
        return boundary.Build(closed: false);
    }

    private static void AddNaturalSurfacePatches(SolidBoundary boundary, BSplineSurface surface, BSplineSurface[] patches,
        double modelTolerance, CancellationToken cancellationToken)
    {
        var domain = surface.ActiveSurfaceBounds;
        var closedU = surface.CreateIsoCurveAtU(domain.Min.X).FitsAlignedCurve(surface.CreateIsoCurveAtU(domain.Max.X), modelTolerance);
        var closedV = surface.CreateIsoCurveAtV(domain.Min.Y).FitsAlignedCurve(surface.CreateIsoCurveAtV(domain.Max.Y), modelTolerance);
        AddNaturalFaces(boundary, patches, domain, closedU, closedV, modelTolerance, cancellationToken);
    }

    private static (double[] U, double[] V) ReadNaturalFaceBreaks(BSplineSurface surface, SurfaceContinuityLevel continuity)
    {
        var (u, v) = surface.FindKnotsByMaxContinuity(continuity);
        return (WithEnds(u, surface.ActiveSurfaceBounds.U), WithEnds(v, surface.ActiveSurfaceBounds.V));

        static double[] WithEnds(double[] knots, ParameterInterval range)
        {
            const double boundaryTolerance = 1e-6;
            var result = new List<double> { range.Min };
            foreach (var knot in knots)
                if (knot - result[^1] > boundaryTolerance && range.Max - knot > boundaryTolerance)
                    result.Add(knot);
            result.Add(range.Max);
            return result.ToArray();
        }
    }

    private static (BSplineSurface[] Patches, bool HasPoleSplit) PartitionNaturalFaces(BSplineSurface surface,
        double[] u, double[] v, double tolerance, CancellationToken cancellationToken)
    {
        var patches = new List<BSplineSurface>();
        var hasPoleSplit = false;
        for (var i = 1; i < u.Length; i++)
            for (var j = 1; j < v.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var initial = u.Length == 2 && v.Length == 2 ? surface : surface.Extract(new(u[i - 1], v[j - 1], u[i], v[j]));
                foreach (var strip in PartitionPoleAxis(initial, alongU: true))
                    patches.AddRange(PartitionPoleAxis(strip, alongU: false));
            }
        return (patches.ToArray(), hasPoleSplit);

        IEnumerable<BSplineSurface> PartitionPoleAxis(BSplineSurface patch, bool alongU)
        {
            var bounds = patch.ActiveSurfaceBounds;
            var range = alongU ? bounds.U : bounds.V;
            var knots = (alongU ? patch.KnotsU : patch.KnotsV).ToArray().Distinct()
                .Where(value => value >= range.Min && value <= range.Max).ToArray();
            if (knots.Length == 2)
                return [patch];

            var collapsed = new bool[knots.Length];
            for (var i = 0; i < knots.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var curve = alongU ? patch.CreateIsoCurveAtU(knots[i]) : patch.CreateIsoCurveAtV(knots[i]);
                collapsed[i] = FitsSweepPoint(curve, curve.ControlPoints[0], tolerance);
            }
            if (collapsed.All(value => value) || !collapsed.AsSpan(1, collapsed.Length - 2).Contains(true))
                return [patch];

            hasPoleSplit = true;
            var pieces = new List<BSplineSurface>();
            var start = range.Min;
            for (var i = 1; i < knots.Length; i++)
            {
                if (!collapsed[i] && i != knots.Length - 1)
                    continue;
                var stop = knots[i];
                var cut = alongU ? new Bounds2d(start, bounds.Min.Y, stop, bounds.Max.Y) :
                    new Bounds2d(bounds.Min.X, start, bounds.Max.X, stop);
                pieces.Add(patch.Extract(cut));
                start = stop;
            }
            return pieces;
        }
    }

    private static (BrepEdgeId?[] Start, BrepEdgeId?[] End) AddNaturalFaces(SolidBoundary boundary, BSplineSurface[] patches,
        Bounds2d domain, bool closedU, bool closedV, double tolerance, CancellationToken cancellationToken) =>
        new NaturalFaceAssembly(boundary, domain, closedU, closedV, tolerance, cancellationToken).Build(patches);
}
