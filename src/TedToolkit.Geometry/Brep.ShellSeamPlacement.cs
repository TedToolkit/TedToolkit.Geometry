// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the cone and cylinder placement and angular windows in solidcore/src/offset/shell_seams.rs.

namespace TedToolkit.Geometry;

/// <summary>Describes the outcome of selecting a clear meridian before shelling an analytic band.</summary>
public enum ShellSeamPlacementStatus
{
    /// <summary>The seam can move to the selected radial direction.</summary>
    Turn,
    /// <summary>The face does not have a supported full analytic sweep.</summary>
    NotClosedBand,
    /// <summary>The face boundary has no usable shared seam.</summary>
    MissingSeam,
    /// <summary>No hole or rim feature needs clearance.</summary>
    NoFeature,
    /// <summary>A feature has no usable angular enclosure.</summary>
    FeatureNotEnclosed,
    /// <summary>The angle of an inner loop spans at least half a turn.</summary>
    FeatureSpansHalfTurn,
    /// <summary>The features leave no free angular interval.</summary>
    NoGap,
    /// <summary>The current seam is already at the selected meridian within the angular threshold.</summary>
    AlreadyClear,
}

/// <summary>A shell seam placement decision in the input face's analytic frame.</summary>
/// <param name="Status">The outcome of the placement query.</param>
/// <param name="Direction">The selected radial direction for a turn.</param>
/// <param name="FreeAngularWindow">The widest clear interval in radians. It can extend past one turn.</param>
public readonly record struct ShellSeamPlacement(ShellSeamPlacementStatus Status, Vector3d? Direction = null,
    ParameterInterval? FreeAngularWindow = null);

public sealed partial class Brep
{
    /// <summary>Finds the widest meridian gap around a cylindrical, conical or ring-torus band.</summary>
    /// <param name="face">The face to inspect.</param>
    /// <param name="cancellationToken">Cancels edge and loop enclosure.</param>
    /// <returns>The selected radial direction and gap, or the reason the face keeps its current seam.</returns>
    /// <remarks>Angles are measured about the analytic axis from its labeled X direction. The query reads the
    /// trimmed spatial edge hulls from the supplied snapshot. The torus path selects a meridian for a feature on a rim.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face is not in this body.</exception>
    /// <exception cref="ArithmeticException">A trimmed spline hull exceeds the finite range.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public ShellSeamPlacement GetShellSeamPlacement(BrepFaceId face, CancellationToken cancellationToken = default) =>
        GetShellSeamPlacement(face, includeRimFeatures: true, shellDistance: 0, cancellationToken);

    internal ShellSeamPlacement GetShellSeamPlacement(BrepFaceId face, bool includeRimFeatures, double shellDistance,
        CancellationToken cancellationToken)
    {
        var source = RequireFaceForQuery(face);
        cancellationToken.ThrowIfCancellationRequested();
        var ring = source.SurfaceLabel as TorusFaceLabel;
        var frame = source.SurfaceLabel switch
        {
            CylinderFaceLabel cylinder => (Frame3d?)cylinder.Frame,
            ConeFaceLabel cone => cone.Frame,
            TorusFaceLabel torus when torus.MajorRadius > torus.MinorRadius && torus.MinorRadius > 0 => torus.Frame,
            _ => null,
        };
        if (frame is not { } support)
            return new(ShellSeamPlacementStatus.NotClosedBand);
        BSplineSurface chart;
        bool sweepAlongU;
        if (ring is not null)
        {
            chart = source.Surface;
            if (!TryReadTorusShellSweep(source, support, out sweepAlongU))
                return new(ShellSeamPlacementStatus.NotClosedBand);
        }
        else
        {
            if (!TryReadSeamBandChart(source, out chart, out _))
                return new(ShellSeamPlacementStatus.NotClosedBand);
            sweepAlongU = true;
        }
        var domain = chart.ActiveSurfaceBounds;
        var first = sweepAlongU ? chart.Evaluate(domain.U.Min, domain.V.Midpoint) : chart.Evaluate(domain.U.Midpoint, domain.V.Min);
        var last = sweepAlongU ? chart.Evaluate(domain.U.Max, domain.V.Midpoint) : chart.Evaluate(domain.U.Midpoint, domain.V.Max);
        if (!(first.OffsetFrom(last).Length <= Tolerance))
            return new(ShellSeamPlacementStatus.NotClosedBand);

        BrepEdgeId? anchor = null;
        var windows = new List<ParameterInterval>();
        var hasRimFeature = false;
        foreach (var loopId in source.Loops)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loop = GetLoop(loopId);
            var edges = new HashSet<BrepEdgeId>();
            var seams = new HashSet<BrepEdgeId>();
            for (var i = 0; i < loop.TrimCount; i++)
            {
                if (loop.GetTrim(i).Edge is not { } id)
                    return new(ShellSeamPlacementStatus.FeatureNotEnclosed);
                if (edges.Add(id) && IsShellBandSeam(face, id))
                {
                    if (ring is not null && !IsTorusShellMeridian(source, id, sweepAlongU))
                        return new(ShellSeamPlacementStatus.MissingSeam);
                    seams.Add(id);
                }
            }
            if (seams.Count == 0)
            {
                if (ReadShellLoopWindow(support, edges, cancellationToken, out var window) is { } reason)
                    return new(reason);
                windows.Add(window);
                continue;
            }
            anchor ??= seams.First();
            var count = windows.Count;
            if (AddShellRimWindows(support, edges, seams, windows, includeRimFeatures, cancellationToken) is { } rimReason)
                return new(rimReason);
            hasRimFeature |= windows.Count > count;
        }
        if (anchor is not { } seam || GetEdge(seam).StartVertex is not { } vertex ||
            ReadShellMeridian(support, GetVertex(vertex).Point) is not { } current)
            return new(ShellSeamPlacementStatus.MissingSeam);
        if (windows.Count == 0 || ring is not null && !hasRimFeature)
            return new(ShellSeamPlacementStatus.NoFeature);
        if (WidestShellMeridianGap(windows) is not { } gap)
            return new(ShellSeamPlacementStatus.NoGap);
        if (ring is not null)
            return ChooseTorusShellMeridian(face, ring, source.FirstSideIsReversed, gap, current, shellDistance, cancellationToken);

        var center = gap.Midpoint;
        var delta = WrapShellMeridian(center - current);
        if (Math.Min(delta, Math.Tau - delta) <= .001 * Math.Tau)
            return new(ShellSeamPlacementStatus.AlreadyClear, FreeAngularWindow: gap);
        return new(ShellSeamPlacementStatus.Turn, ShellRadialDirection(support, center), gap);
    }

    private bool IsShellBandSeam(BrepFaceId face, BrepEdgeId edge)
    {
        var uses = GetRadialEdgeUses(edge);
        return uses.Length == 2 && uses[0].Face == face && uses[1].Face == face;
    }

    private ShellSeamPlacementStatus? ReadShellLoopWindow(Frame3d frame, HashSet<BrepEdgeId> edges,
        CancellationToken cancellationToken, out ParameterInterval window)
    {
        var angles = new List<double>();
        window = default;
        foreach (var id in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (ReadShellFeatureCurve(GetEdge(id)) is not { } curve || !ReadShellMeridians(frame, curve.ControlPoints, angles))
                return ShellSeamPlacementStatus.FeatureNotEnclosed;
        }
        return ReadShellCover(angles, out window);
    }

    private ShellSeamPlacementStatus? AddShellRimWindows(Frame3d frame, HashSet<BrepEdgeId> edges, HashSet<BrepEdgeId> seams,
        List<ParameterInterval> windows, bool includeRimFeatures, CancellationToken cancellationToken)
    {
        var seamVertices = new HashSet<BrepVertexId>();
        foreach (var id in seams)
        {
            var seam = GetEdge(id);
            if (seam.StartVertex is not { } first || seam.EndVertex is not { } last)
                return ShellSeamPlacementStatus.MissingSeam;
            seamVertices.Add(first);
            seamVertices.Add(last);
        }
        foreach (var id in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                return ShellSeamPlacementStatus.MissingSeam;
            if (seams.Contains(id) || start == end)
                continue;
            if (ReadShellFeatureCurve(edge) is not { } curve)
                return ShellSeamPlacementStatus.FeatureNotEnclosed;
            if (IsShellParallel(frame, curve, Math.Max(edge.Tolerance, Tolerance)))
                continue;
            if (!includeRimFeatures)
                return ShellSeamPlacementStatus.NotClosedBand;
            if (!AddVertex(start) || !AddVertex(end))
                return ShellSeamPlacementStatus.FeatureNotEnclosed;
            if (AddShellFeaturePieces(frame, curve, windows, cancellationToken) is { } reason)
                return reason;
        }
        return null;

        bool AddVertex(BrepVertexId id)
        {
            if (seamVertices.Contains(id))
                return true;
            if (ReadShellMeridian(frame, GetVertex(id).Point) is not { } angle)
                return false;
            windows.Add(new(angle, angle));
            return true;
        }
    }

    private static ShellSeamPlacementStatus? AddShellFeaturePieces(Frame3d frame, BSplineCurve curve,
        List<ParameterInterval> windows, CancellationToken cancellationToken)
    {
        var pending = new Stack<(BSplineCurve Curve, int Depth)>();
        pending.Push((curve, 0));
        var angles = new List<double>();
        while (pending.TryPop(out var piece))
        {
            cancellationToken.ThrowIfCancellationRequested();
            angles.Clear();
            if (!ReadShellMeridians(frame, piece.Curve.ControlPoints, angles))
                return ShellSeamPlacementStatus.FeatureNotEnclosed;
            if (ReadShellCover(angles, out var window) is not { } reason)
            {
                windows.Add(window);
                continue;
            }
            if (reason != ShellSeamPlacementStatus.FeatureSpansHalfTurn || piece.Depth == 6)
                return reason;
            var domain = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
            pending.Push((piece.Curve.Extract(new(domain.Min, domain.Midpoint)), piece.Depth + 1));
            pending.Push((piece.Curve.Extract(new(domain.Midpoint, domain.Max)), piece.Depth + 1));
        }
        return null;
    }

    private static bool IsShellParallel(Frame3d frame, BSplineCurve curve, double tolerance)
    {
        var first = curve.ControlPoints[0];
        foreach (var point in curve.ControlPoints)
            if (!(Math.Abs(point.OffsetFrom(first).Dot(frame.ZAxis)) <= tolerance))
                return false;
        return true;
    }

    private static BSplineCurve? ReadShellFeatureCurve(BrepEdge edge) =>
        BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) ??
        (edge.Curve is Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d ? BrepCurveGeometry.ToBoundedSpline(edge, 0) : null);

    private static bool ReadShellMeridians(Frame3d frame, ReadOnlySpan<Point3d> points, List<double> angles)
    {
        foreach (var point in points)
        {
            if (ReadShellMeridian(frame, point) is not { } angle)
                return false;
            angles.Add(angle);
        }
        return true;
    }

    private static double? ReadShellMeridian(Frame3d frame, Point3d point)
    {
        var local = frame.ToLocal(point);
        return local.IsFinite && double.Hypot(local.X, local.Y) > 1e-6 ? WrapShellMeridian(Math.Atan2(local.Y, local.X)) : null;
    }

    internal static ShellSeamPlacementStatus? ReadShellCover(List<double> angles, out ParameterInterval window)
    {
        window = default;
        if (angles.Count == 0)
            return ShellSeamPlacementStatus.FeatureNotEnclosed;
        angles.Sort();
        var gap = angles[0] + Math.Tau - angles[^1];
        var start = angles[0];
        for (var i = 1; i < angles.Count; i++)
        {
            var length = angles[i] - angles[i - 1];
            if (length > gap)
                (gap, start) = (length, angles[i]);
        }
        var width = Math.Max(0, Math.Tau - gap);
        if (!(width < Math.PI))
            return ShellSeamPlacementStatus.FeatureSpansHalfTurn;
        window = new(start, start + width);
        return null;
    }

    internal static ParameterInterval? WidestShellMeridianGap(List<ParameterInterval> windows)
    {
        if (windows.Count == 0)
            return null;
        windows.Sort(static (a, b) => a.Min.CompareTo(b.Min));
        var first = windows[0].Min;
        var reach = first;
        foreach (var window in windows)
            reach = Math.Max(reach, window.Max - Math.Tau);
        ParameterInterval? best = null;
        for (var i = 0; i <= windows.Count; i++)
        {
            var window = i < windows.Count ? windows[i] : new ParameterInterval(first + Math.Tau, first + Math.Tau);
            if (window.Min - reach > (best?.Length ?? 0))
                best = new(reach, window.Min);
            reach = Math.Max(reach, window.Max);
        }
        if (best is not { } free)
            return null;
        var start = WrapShellMeridian(free.Min);
        return new(start, start + free.Length);
    }

    private static double WrapShellMeridian(double value)
    {
        var wrapped = PeriodicParameterMath.PositiveRemainder(value, Math.Tau);
        return wrapped >= Math.Tau ? 0 : wrapped;
    }

    private static Vector3d ShellRadialDirection(Frame3d frame, double angle)
    {
        var (sin, cos) = Math.SinCos(angle);
        return frame.XAxis.Scale(cos).Add(frame.YAxis.Scale(sin));
    }
}
