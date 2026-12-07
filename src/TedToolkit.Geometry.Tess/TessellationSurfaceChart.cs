// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/mesher/surface.rs and the shared chart queries in solidcore-tess/src/eval.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

/// <summary>Prepares a surface evaluator and maps authored trim parameters into its chart.</summary>
/// <remarks>Analytic angular coordinates are in radians. The map preserves the authored natural orientation.</remarks>
public sealed class TessellationSurfaceChart
{
    private readonly SurfaceEvaluationPlan? _plan;

    private TessellationSurfaceChart(ISurface3d evaluator, Bounds2d domain, SurfaceEvaluationPlan? plan)
    {
        Evaluator = evaluator;
        _plan = plan;
        Domain = new(MapParameters(domain.Min), MapParameters(domain.Max));
    }

    /// <summary>Gets the exact evaluator in the prepared parameters.</summary>
    public ISurface3d Evaluator { get; }

    /// <summary>Gets the supplied parameter rectangle expressed in the evaluator's coordinates.</summary>
    public Bounds2d Domain { get; }

    /// <summary>Prepares a portable surface with its authored finite chart rectangle.</summary>
    /// <param name="surface">The surface definition owning the trim parameters.</param>
    /// <param name="domain">The positive-area rectangle in the authored coordinates.</param>
    /// <returns>The prepared evaluator and mapping from the record's trim coordinates.</returns>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentException">The domain or definition is invalid.</exception>
    /// <exception cref="NotSupportedException">The surface has no supported evaluator in this chart.</exception>
    public static TessellationSurfaceChart Create(SurfaceRecord surface, Bounds2d domain)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!(domain.Width > 0 && domain.Height > 0 && double.IsFinite(domain.Width) && double.IsFinite(domain.Height)))
            throw new ArgumentException("The authored rectangle must have finite positive extents.", nameof(domain));
        return Prepare(SurfaceConverter.ToKernel(surface), domain);
    }

    /// <summary>Prepares the chart that owns the face's original trim parameters.</summary>
    /// <param name="face">The face with an authored plane or spline chart.</param>
    /// <returns>The evaluator of the face's authored surface and parameter rectangle.</returns>
    /// <exception cref="ArgumentNullException">The face is null.</exception>
    /// <exception cref="ArgumentException">The face has no complete authored chart.</exception>
    public static TessellationSurfaceChart Create(FaceRecord face)
    {
        ArgumentNullException.ThrowIfNull(face);
        if (face.Plane is { } plane && face.Surface is null && face.ModeledDomain is { } bounds)
            return Create(plane, Rectangle(bounds));
        if (face.Surface is { } spline && face.Plane is null)
        {
            var evaluator = (BSplineSurface)SurfaceConverter.ToKernel(spline);
            var domain = face.ModeledDomain is { } rectangle ? Rectangle(rectangle) : evaluator.ActiveSurfaceBounds;
            if (!(domain.Width > 0 && domain.Height > 0 && double.IsFinite(domain.Width) && double.IsFinite(domain.Height)))
                throw new ArgumentException("The authored rectangle must have finite positive extents.", nameof(face));
            return Prepare(evaluator, domain);
        }
        throw new ArgumentException("The face requires one authored chart.", nameof(face));

        static Bounds2d Rectangle(FaceDomainRecord domain) => new(domain.UStart, domain.VStart, domain.UEnd, domain.VEnd);
    }

    /// <summary>Maps an authored parameter pair to the prepared evaluator without wrapping periodic copies.</summary>
    /// <exception cref="ArgumentOutOfRangeException">A coordinate is nonfinite.</exception>
    public Point2d MapParameters(Point2d parameters)
    {
        if (!parameters.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(parameters));
        return _plan?.ToEvaluatorParameters(parameters) ?? parameters;
    }

    /// <summary>Maps a point in the evaluator's chart back to the authored trim coordinates.</summary>
    /// <param name="parameters">The finite evaluator parameters, including any whole turns.</param>
    /// <returns>The corresponding unwrapped parameters of the authored surface.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A coordinate is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The mapped coordinates exceed double precision.</exception>
    public Point2d GetAuthoredParameters(Point2d parameters)
    {
        if (!parameters.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(parameters));
        return _plan?.ToSourceParameters(parameters) ?? parameters;
    }

    /// <summary>Resolves a spatial point to the prepared surface chart within a model-space tolerance.</summary>
    /// <param name="point">The finite position on or near the surface.</param>
    /// <param name="tolerance">The finite nonnegative distance allowed between the lifted result and the point.</param>
    /// <param name="parameters">The evaluator coordinates when a point was resolved.</param>
    /// <param name="near">An optional evaluator parameter pair that selects a periodic turn.</param>
    /// <returns>True when the shared surface evaluator can resolve the point within tolerance.</returns>
    /// <exception cref="ArgumentException">The point or hint is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    public bool TryGetEvaluatorParameters(Point3d point, double tolerance, out Point2d parameters, Point2d? near = null)
    {
        if (_plan is { } plan)
            return plan.TryGetEvaluatorParameters(point, tolerance, out parameters, near);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!point.IsFinite || near is { IsFinite: false })
            throw new ArgumentException("The point and parameter hint must be finite.");
        parameters = default;
        return false;
    }

    internal static ISurface3d AuthoredEvaluator(BrepFace face) => (ISurface3d?)face.Plane ?? face.Surface;

    private static TessellationSurfaceChart Prepare(ISurface3d surface, Bounds2d domain)
    {
        // Imported profiles may already have an exact managed evaluator in their authored coordinates.
        if (surface is PlacedRevolutionSurface3d { Profile: not (LineSegment3d or BSplineCurve or HomogeneousBSplineCurve { Degree: > 0 }) })
            return new(surface, domain, null);
        var plan = SurfaceEvaluationPlan.Create(surface, domain);
        return new(plan.Evaluator, domain, plan);
    }
}
