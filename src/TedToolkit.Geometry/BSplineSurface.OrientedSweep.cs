// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts N_CreateSweepScale and SmBSplineSurface::CreateSweepSurface in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Controls the moving frame and spline degree used by a swept surface.</summary>
/// <param name="Axis">The output parameter that advances along the trajectory.</param>
/// <param name="Degree">The sweep degree from 1 to 32767. Null chooses it from the trajectory and scale.</param>
/// <param name="InitialNormal">The local Z direction at the first section. Null derives it from the initial tangent.</param>
/// <param name="NormalField">A spline of local Z directions on the trajectory domain. Null transports the initial normal.</param>
public sealed record SurfaceSweepOptions(SurfaceParameterAxis Axis = SurfaceParameterAxis.U, int? Degree = null,
    Vector3d? InitialNormal = null, BSplineCurve? NormalField = null)
{
    /// <summary>Gets the optional section parameter where the unscaled section passes through its local origin.</summary>
    /// <remarks>The surface isocurve at this parameter is the original trajectory with its parameterization.</remarks>
    public double? TrajectorySectionParameter { get; init; }
}

public sealed partial class BSplineSurface
{
    /// <summary>Fits a surface by carrying a scaled section in a moving frame along a spline trajectory.</summary>
    /// <param name="profile">The section in local XYZ coordinates with the trajectory tangent along local X. Its degree can be at most 32767.</param>
    /// <param name="trajectory">A regular spline trajectory with matching tangent directions at internal knots and degree at most 32767.</param>
    /// <param name="tolerance">A finite positive model-space sampling and knot-removal tolerance.</param>
    /// <param name="scaleCurve">The optional per-axis scale, defined over the trajectory's parameter interval.</param>
    /// <param name="options">The output direction, degree, normal selection, and optional exact trajectory isocurve.</param>
    /// <returns>A spline sweep with the original section domain.</returns>
    /// <remarks>
    /// The scale is applied before the frame transformation. Each straight or curved trajectory piece has
    /// one unit of sweep parameter unless an exact trajectory isocurve is specified. That mode retains the
    /// trajectory domain and needs a sweep degree at least as high as the trajectory degree.
    /// Fits of degree two or higher constrain the endpoint cross-boundary tangent directions. The tolerance
    /// governs the sampled approximation.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The profile or trajectory is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, axis, or degree is invalid.</exception>
    /// <exception cref="ArgumentException">The curve domains or moving frame inputs are incompatible.</exception>
    /// <exception cref="ArithmeticException">The trajectory tangent, frame, or fitted spline cannot be represented.</exception>
    public static BSplineSurface CreateSweep(BSplineCurve profile, BSplineCurve trajectory, double tolerance,
        BSplineCurve? scaleCurve = null, SurfaceSweepOptions? options = null) =>
        CreateSweepCore(profile, trajectory, tolerance, scaleCurve, options, preservePathParameters: false);

    internal static BSplineSurface CreatePathFrameSweep(BSplineCurve profile, BSplineCurve trajectory,
        Vector3d initialNormal, double tolerance, BSplineCurve? scale = null) => CreateSweepCore(profile, trajectory, tolerance, scale,
            new(InitialNormal: initialNormal), preservePathParameters: true);

    internal static BSplineSurface CreatePlacedPathFrameSweep(BSplineCurve profile, BSplineCurve trajectory,
        Vector3d initialNormal, Vector3d? up, double tolerance, Span<Transform3d> placements,
        out ProceduralPathSweepSurface3d? definition) =>
        CreatePlacedPathFrameSweep(profile, trajectory, initialNormal, up, tolerance, placements, null, out definition);

    internal static BSplineSurface CreatePlacedPathFrameSweep(BSplineCurve profile, BSplineCurve trajectory,
        Vector3d initialNormal, Vector3d? up, double tolerance, Span<Transform3d> placements, BSplineCurve? scale,
        out ProceduralPathSweepSurface3d? definition)
    {
        definition = null;
        var field = up is { } direction ? new BSplineCurve(1, [direction.AsPoint(), direction.AsPoint()],
            [trajectory.DomainStart, trajectory.DomainStart, trajectory.DomainEnd, trajectory.DomainEnd]) : null;
        var options = field is null ? new SurfaceSweepOptions(InitialNormal: initialNormal) : new(NormalField: field);
        if (field is null && scale is null && ProceduralPathSweepSurface3d.TryCreate(profile, trajectory, initialNormal, out var sweep) &&
            sweep.FormDeviationBound <= tolerance)
        {
            if (!placements.IsEmpty)
            {
                var pieces = SampleSweepPath(trajectory, null, null, trajectory.Degree, tolerance);
                var frames = BuildSweepFrames(trajectory, pieces, options, placedTransport: true, upright: false);
                WriteSweepPlacements(pieces, frames, placements);
            }
            definition = sweep;
            return sweep.NurbsForm;
        }
        return CreateSweepCore(profile, trajectory, tolerance, scale, options, preservePathParameters: true,
            placements, placedTransport: true, upright: field is not null);
    }

    private static BSplineSurface CreateSweepCore(BSplineCurve profile, BSplineCurve trajectory, double tolerance,
        BSplineCurve? scaleCurve, SurfaceSweepOptions? options, bool preservePathParameters,
        Span<Transform3d> placements = default, bool placedTransport = false, bool upright = false)
    {
        ArgumentNullException.ThrowIfNull(profile);
        ArgumentNullException.ThrowIfNull(trajectory);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        options ??= new();
        // N_CreateSweepScale uses signed 16-bit degrees when sizing its section and path arrays.
        if (options.Axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V) || options.Degree is < 1 or > short.MaxValue)
            throw new ArgumentOutOfRangeException(nameof(options));
        if (profile.Degree > short.MaxValue)
            throw new ArgumentOutOfRangeException(nameof(profile), "The sweep section degree cannot exceed 32767.");
        if (trajectory.Degree > short.MaxValue)
            throw new ArgumentOutOfRangeException(nameof(trajectory), "The sweep trajectory degree cannot exceed 32767.");
        if (options.InitialNormal is { } normal && (!normal.IsFinite || normal == default || options.NormalField is not null))
            throw new ArgumentException("Supply a finite nonzero initial normal or a normal field.", nameof(options));
        ValidateSweepField(trajectory, scaleCurve, nameof(scaleCurve));
        ValidateSweepField(trajectory, options.NormalField, nameof(options));
        var degree = options.Degree ?? Math.Min(3, trajectory.Degree);
        if (options.Degree is null && scaleCurve is not null && scaleCurve.Degree > degree)
            degree = 3;

        var section = PrepareSweptProfile(profile);
        if (options.TrajectorySectionParameter is { } parameter)
        {
            ValidateSweepGuide(section, parameter);
            if (options.Degree is null)
                degree = Math.Max(degree, trajectory.Degree);
            else if (degree < trajectory.Degree)
                throw new ArgumentException("An exact trajectory guide requires at least the trajectory's degree.", nameof(options));
        }
        var pieces = SampleSweepPath(trajectory, scaleCurve, options.NormalField, degree, tolerance);
        var frames = BuildSweepFrames(trajectory, pieces, options, placedTransport, upright);
        if (!placements.IsEmpty)
            WriteSweepPlacements(pieces, frames, placements);
        var patches = new BSplineSurface[pieces.Length];
        for (var i = 0; i < patches.Length; i++)
            patches[i] = options.TrajectorySectionParameter is { } guideSite
                ? FitGuidedSweepPiece(section, pieces[i], frames, scaleCurve, options.NormalField, degree, tolerance, guideSite)
                : FitSweepPiece(section, pieces[i], frames, scaleCurve, options.NormalField, degree, tolerance,
                    preservePathParameters: preservePathParameters);
        var surface = patches.Length == 1 ? patches[0] :
            JoinSweepPatches(patches, preservePathParameters || options.TrajectorySectionParameter.HasValue);
        return options.Axis == SurfaceParameterAxis.U ? surface : surface.SwapUV();
    }

    private static void ValidateSweepField(BSplineCurve trajectory, BSplineCurve? field, string name)
    {
        if (field is not null && (field.DomainStart != trajectory.DomainStart || field.DomainEnd != trajectory.DomainEnd))
            throw new ArgumentException("The field must have the same active domain as the trajectory.", name);
    }

    internal static BSplineSurface JoinSweepPatches(BSplineSurface[] patches, bool preserveParameters)
    {
        var degreeU = patches.Max(static patch => patch.DegreeU);
        var degreeV = patches.Max(static patch => patch.DegreeV);
        for (var i = 0; i < patches.Length; i++)
            patches[i] = patches[i].ElevateDegreeU(degreeU).ElevateDegreeV(degreeV);
        AlignSurfaceBases(patches, alongU: false, degreeV, preserveParameters ? 0 : 1e-8);

        var countV = patches[0].ControlPointCountV;
        var points = new List<Point3d>();
        var weights = new List<double>();
        var knots = new List<double>();
        for (var i = 0; i < patches.Length; i++)
        {
            var patch = patches[i];
            if (i == 0)
                knots.AddRange(patch.KnotsU);
            else
            {
                knots.RemoveAt(knots.Count - 1);
                if (preserveParameters)
                    knots.AddRange(patch.KnotsU[(degreeU + 1)..]);
                else
                {
                    foreach (var knot in patch.KnotsU[(degreeU + 1)..])
                        knots.Add(i + knot);
                    var offset = points.Count - countV;
                    for (var j = 0; j < countV; j++)
                        points[offset + j] = points[offset + j].Midpoint(patch.ControlPoints[j]);
                }
            }
            var start = i == 0 ? 0 : countV;
            points.AddRange(patch.ControlPoints[start..]);
            if (!patch.Weights.IsEmpty)
                weights.AddRange(patch.Weights[start..]);
        }
        return new(degreeU, degreeV, points.ToArray(), knots.ToArray(), patches[0].KnotsV, weights.ToArray());
    }
}
