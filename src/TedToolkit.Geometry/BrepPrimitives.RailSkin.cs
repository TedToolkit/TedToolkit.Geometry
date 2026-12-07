// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the wire refinement in sweep/loft_rails.rs and the rail correspondence in nurbs/certificate.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Controls how a rail affects the cross-section frame.</summary>
public enum RailFit
{
    /// <summary>Scales both directions perpendicular to the direction of travel.</summary>
    Scale,
    /// <summary>Scales across the rail chord and preserves the third direction's length.</summary>
    Stretch,
}

/// <summary>Controls rail placement, skin interpolation and error certification.</summary>
/// <param name="Tolerance">The positive finite model-space deviation, or the size fraction for relative tolerances.</param>
/// <param name="Fit">The cross-section scale mode.</param>
/// <param name="Degree">The target interpolation degree along the wires, from one through three.</param>
/// <param name="Closed">Whether the loft profiles run around closed loops.</param>
/// <param name="CapEnds">Whether to sew planar caps onto the ends of a closed loft.</param>
/// <param name="MaximumWires">The maximum number of authored and inserted stations together.</param>
/// <param name="ModelTolerance">The positive finite model distance used to join profiles and locate rail anchors.</param>
public sealed record RailSkinOptions(double Tolerance, RailFit Fit = RailFit.Scale, int Degree = 3,
    bool Closed = false, bool CapEnds = false, int MaximumWires = 257, double ModelTolerance = Brep.DefaultTolerance)
{
    /// <summary>Gets whether the tolerance is a fraction of the section control bounds' model-space diagonal.</summary>
    public bool IsRelativeTolerance { get; init; }

    /// <summary>Creates options with a rail deviation proportional to the size of the loft or sweep.</summary>
    /// <param name="fraction">The positive finite fraction to apply to the size, with a model-space floor of 1e-6.</param>
    /// <exception cref="ArgumentOutOfRangeException">The fraction is nonpositive or nonfinite.</exception>
    public static RailSkinOptions Relative(double fraction)
    {
        if (!(fraction > 0 && double.IsFinite(fraction)))
            throw new ArgumentOutOfRangeException(nameof(fraction));
        return new(fraction) { IsRelativeTolerance = true };
    }
}

/// <summary>A loft cross-section described by its plane and ordered curves.</summary>
/// <param name="Plane">The plane whose unique crossing with each rail locates its anchor.</param>
/// <param name="Curves">The profile's ordered curves. Each curve pairs with the same position in every section.</param>
public sealed record RailLoftSection(Plane3d Plane, ImmutableArray<ICurve3d> Curves);

/// <summary>A skinned B-rep with the station count and per-rail deviation certificates.</summary>
/// <param name="Body">The sewn sheet or capped solid.</param>
/// <param name="WireCount">The total number of interpolated wires.</param>
/// <param name="RailBounds">Model-space upper bounds in the original rail order.</param>
public sealed record RailSkinResult(Brep Body, int WireCount, ImmutableArray<double> RailBounds);

/// <summary>The wire budget ended before the rail tolerance could be proved.</summary>
public sealed class RailSkinToleranceException : InvalidOperationException
{
    internal RailSkinToleranceException(double tolerance, double reachedBound, int wireCount)
        : base($"Could not prove rail deviation within {tolerance:R} using {wireCount} wires. Last upper bound was {reachedBound:R}.") =>
        (Tolerance, ReachedBound, WireCount) = (tolerance, reachedBound, wireCount);

    /// <summary>Gets the requested model-space deviation.</summary>
    public double Tolerance { get; }

    /// <summary>Gets the last upper bound, or positive infinity before the first skin could be certified.</summary>
    public double ReachedBound { get; }

    /// <summary>Gets the number of wires considered before the next refinement would exceed the budget.</summary>
    public int WireCount { get; }
}

public static partial class BrepPrimitives
{
    private readonly record struct RailContact(double Parameter, Point3d Position);
    private sealed record RailWire(double Station, BSplineCurve[] Curves, RailContact[] Hits);
    internal readonly record struct RailNode(double Parameter, Point2d Uv);

    private static void ValidateRailSkinOptions(RailSkinOptions options)
    {
        ArgumentNullException.ThrowIfNull(options);
        if (!(options.Tolerance > 0 && double.IsFinite(options.Tolerance)) ||
            !(options.ModelTolerance > 0 && double.IsFinite(options.ModelTolerance)) ||
            options.Fit is not (RailFit.Scale or RailFit.Stretch) || options.Degree is < 1 or > 3 ||
            options.MaximumWires < 1)
            throw new ArgumentOutOfRangeException(nameof(options));
    }

    private static RailSkinOptions ResolveRailTolerance(RailSkinOptions options, double size)
    {
        if (!options.IsRelativeTolerance)
            return options;
        var resolved = Math.Max(1e-6, options.Tolerance * size);
        if (!double.IsFinite(resolved))
            throw new ArgumentOutOfRangeException(nameof(options), "The relative rail tolerance exceeds the finite model range.");
        return options with { Tolerance = resolved, IsRelativeTolerance = false };
    }

    private static RailSkinResult RefineRailSkin(List<RailWire> wires, BSplineCurve[] rails, RailSkinOptions options,
        Func<double, RailWire> place, CancellationToken cancellationToken)
    {
        var pending = new List<double>(wires.Count - 1);
        for (var i = 0; i < wires.Count - 1; i++)
            pending.Add(double.Lerp(wires[i].Station, wires[i + 1].Station, .5));
        var reached = double.PositiveInfinity;
        while (wires.Count <= options.MaximumWires - pending.Count)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var station in pending)
                wires.Add(place(station));
            wires.Sort(static (a, b) => a.Station.CompareTo(b.Station));
            pending.Clear();

            var surfaces = SkinRailWires(wires, options.Degree, cancellationToken);
            var failing = new bool[wires.Count - 1];
            var bounds = new double[rails.Length];
            for (var i = 0; i < rails.Length; i++)
                bounds[i] = CertifySkinRail(wires, surfaces, i, rails[i], options.Tolerance, failing, cancellationToken);
            reached = bounds.Max();
            for (var i = 0; i < failing.Length; i++)
            {
                if (!failing[i])
                    continue;
                var middle = double.Lerp(wires[i].Station, wires[i + 1].Station, .5);
                if (middle == wires[i].Station || middle == wires[i + 1].Station)
                    throw new RailSkinToleranceException(options.Tolerance, reached, wires.Count);
                pending.Add(middle);
            }
            if (pending.Count == 0)
            {
                var body = BuildRailSkinBody(wires, surfaces, options);
                // Reserve representation error from the same tolerance as the rail certificate.
                var slack = (Math.BitDecrement(options.Tolerance) - reached) * .5;
                body = body.PromotePlanarSkinWalls(surfaces.Length, slack, out var shift, cancellationToken);
                if (shift > 0)
                    for (var i = 0; i < bounds.Length; i++)
                        bounds[i] = Math.BitIncrement(bounds[i] + shift);
                return new(body, wires.Count, [.. bounds]);
            }
        }
        throw new RailSkinToleranceException(options.Tolerance, reached, wires.Count);
    }

    private static BSplineSurface[] SkinRailWires(List<RailWire> wires, int degree, CancellationToken cancellationToken)
        => FitSectionSkin(wires.Select(wire => wire.Curves).ToArray(), wires.Select(wire => wire.Station).ToArray(),
            degree, cancellationToken);

    private static BSplineSurface[] FitSectionSkin(BSplineCurve[][] wires, ReadOnlySpan<double> stations, int degree,
        CancellationToken cancellationToken)
    {
        var surfaces = new BSplineSurface[wires[0].Length];
        var sections = new BSplineCurve[wires.Length];
        var options = new SurfaceLoftOptions(Degree: degree);
        for (var i = 0; i < surfaces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var j = 0; j < sections.Length; j++)
                sections[j] = wires[j][i];
            // Common interpolation sites keep the same station-to-station seam on adjacent strips.
            surfaces[i] = BSplineSurface.CreateLoft(sections, options, stations).Surface;
        }
        return surfaces;
    }

    private static Brep BuildRailSkinBody(List<RailWire> wires, BSplineSurface[] surfaces, RailSkinOptions options)
    {
        var sheets = new Brep[surfaces.Length + (options.CapEnds ? 2 : 0)];
        for (var i = 0; i < surfaces.Length; i++)
            sheets[i] = CreateRectangularSplineSheet(surfaces[i], null);
        if (options.CapEnds)
        {
            sheets[^2] = CreateLinearSweepCore(wires[0].Curves, default, 0, 1, capEnds: true, options.ModelTolerance, null, analyticCaps: true);
            sheets[^1] = CreateLinearSweepCore(wires[^1].Curves, default, 0, 1, capEnds: true, options.ModelTolerance, null, analyticCaps: true);
            if (sheets[^2].Faces.IsEmpty || sheets[^1].Faces.IsEmpty)
                throw new ArgumentException("Capping a loft requires closed planar end loops.");
        }
        if (sheets.Length == 1)
            return sheets[0];

        var sewn = BrepStitcher.StitchAdvanced(sheets, options.ModelTolerance, new(SplitEdgesAtVertices: false));
        var body = BrepStitcher.OrientTrimmedSurfaces(sewn.Body,
            unifyOnly: !options.CapEnds && sewn.RemainingLaminaEdgeCount != 0, modelTolerance: options.ModelTolerance).Body;
        if (options.CapEnds && !body.IsManifoldSolid)
            throw new InvalidOperationException("The rail skin and its end caps did not sew into a solid.");
        return body;
    }

    private static double CertifySkinRail(List<RailWire> wires, BSplineSurface[] surfaces, int railIndex,
        BSplineCurve rail, double tolerance, bool[] failing, CancellationToken cancellationToken)
    {
        var previous = Project(wires[0]);
        var worst = 0d;
        for (var j = 0; j < wires.Count - 1; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = wires[j].Hits[railIndex];
            var b = wires[j + 1].Hits[railIndex];
            var next = Project(wires[j + 1]);
            var candidate = -1;
            var farthest = double.PositiveInfinity;
            for (var i = 0; i < surfaces.Length; i++)
            {
                if (previous[i] is not { } from || next[i] is not { } to)
                    continue;
                var endpointGap = Math.Max(from.Distance, to.Distance);
                if (endpointGap < farthest)
                    (candidate, farthest) = (i, endpointGap);
            }
            if (candidate < 0)
                throw new NotSupportedException("A rail span has no surface containing both projected endpoints.");
            var surface = surfaces[candidate];
            var low = new RailNode(a.Parameter, previous[candidate]!.Value.Parameters);
            var high = new RailNode(b.Parameter, next[candidate]!.Value.Parameters);
            if (low.Parameter > high.Parameter)
                (low, high) = (high, low);
            var bound = farthest <= tolerance && TryCertifyRailSpan(rail, surface, low, high, tolerance, cancellationToken, out var proved)
                ? proved : RailHullDistance(rail, surface);
            worst = Math.Max(worst, bound);
            failing[j] |= bound > tolerance;
            previous = next;
        }
        return worst;

        SurfacePointDrop?[] Project(RailWire wire)
        {
            var point = wire.Hits[railIndex].Position;
            var feet = new SurfacePointDrop?[surfaces.Length];
            for (var i = 0; i < feet.Length; i++)
            {
                var surface = surfaces[i];
                // The skin interpolates this wire. Its section isocurve supplies a witness
                // with an exact station coordinate, including shared strip endpoints.
                var section = surface.CreateIsoCurveAtU(wire.Station);
                if (section.DropPoint(point).Solution is { } foot)
                {
                    var uv = new Point2d(wire.Station, foot.Parameters.Min);
                    feet[i] = SnapRailFoot(surface, point, new(uv, foot.Point, foot.Distance, false), tolerance);
                }
                else if (surface.TryDropPoint(point, out var nearest))
                    feet[i] = SnapRailFoot(surface, point, nearest, tolerance);
            }
            return feet;
        }
    }

    internal static bool TryCertifyRailSpan(BSplineCurve rail, BSplineSurface surface, RailNode a, RailNode b, double tolerance,
        CancellationToken cancellationToken, out double bound)
    {
        var support = new OffsetSurface3d(surface, 0);
        var pending = new Stack<(RailNode Start, RailNode End, int Depth)>();
        pending.Push((a, b, 0));
        bound = 0;
        while (pending.TryPop(out var piece))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (first, last, depth) = piece;
            var middle = double.Lerp(first.Parameter, last.Parameter, .5);
            if (middle <= first.Parameter || middle >= last.Parameter)
                return false;
            var uv = new Point2d(double.Lerp(first.Uv.X, last.Uv.X, .5), double.Lerp(first.Uv.Y, last.Uv.Y, .5));
            var point = rail.Evaluate(middle);
            var guess = surface.Evaluate(uv.X, uv.Y);
            if (guess.OffsetFrom(point).Length <= tolerance)
            {
                if (TryBoundRailLift(rail, surface, first, last, cancellationToken, out var certified)
                    ? certified <= tolerance
                    : ProveLift(first, last, out certified))
                {
                    bound = Math.Max(bound, certified);
                    continue;
                }
            }
            if (depth == 12 || !surface.TryDropPoint(point, out var foot, preferredParameters: uv) || foot.Distance > tolerance)
                return false;
            foot = SnapRailFoot(surface, point, foot, tolerance);
            var node = new RailNode(middle, foot.Parameters);
            pending.Push((node, last, depth + 1));
            pending.Push((first, node, depth + 1));
        }
        return true;

        bool ProveLift(RailNode first, RailNode last, out double certified)
        {
            var curve = new BSplineCurve2d(1, [first.Uv, last.Uv],
                [first.Parameter, first.Parameter, last.Parameter, last.Parameter]);
            return support.TryCertifyLift(curve, rail, new(first.Parameter, last.Parameter), tolerance, out certified);
        }
    }

    private static SurfacePointDrop SnapRailFoot(BSplineSurface surface, Point3d query, SurfacePointDrop foot, double tolerance)
    {
        var bounds = surface.ActiveSurfaceBounds;
        var uv = new Point2d(Snap(foot.Parameters.X, bounds.U), Snap(foot.Parameters.Y, bounds.V));
        if (uv == foot.Parameters)
            return foot;
        var point = surface.Evaluate(uv.X, uv.Y);
        var distance = point.OffsetFrom(query).Length;
        return distance <= tolerance ? foot with { Parameters = uv, Point = point, Distance = distance } : foot;

        static double Snap(double parameter, ParameterInterval interval)
        {
            var threshold = 1e-10 * interval.Length;
            if (parameter - interval.Min <= threshold)
                return interval.Min;
            return interval.Max - parameter <= threshold ? interval.Max : parameter;
        }
    }

    private static double RailHullDistance(BSplineCurve rail, BSplineSurface surface)
    {
        // Positive weights keep both images in these hulls. The outward-rounded L1 diameter
        // remains a valid bound when a tighter correspondence could not be established.
        var hull = Bounds3d.Empty;
        foreach (var point in rail.ControlPoints)
            hull = hull.Include(point);
        foreach (var point in surface.ControlPoints)
            hull = hull.Include(point);
        var size = hull.Size;
        return Math.BitIncrement(Math.BitIncrement(Math.BitIncrement(size.X) + Math.BitIncrement(size.Y)) + Math.BitIncrement(size.Z));
    }

    internal static Vector3d MapRailFrame(Vector3d offset, Vector3d along, Vector3d across, Vector3d nextAlong,
        Vector3d nextAcross, double scale, RailFit fit) =>
        nextAlong.Scale(offset.Dot(along))
            .Add(nextAcross.Scale(scale * offset.Dot(across)))
            .Add(nextAlong.Cross(nextAcross).Scale((fit == RailFit.Scale ? scale : 1) * offset.Dot(along.Cross(across))));
}
