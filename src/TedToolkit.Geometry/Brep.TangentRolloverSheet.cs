// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the shared cross section in FilletBrep::topology_split and the tangent rollover rail trim.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Two round faces sewn along the cross section of a tangent support change.</summary>
/// <param name="Body">The open shell with both round faces.</param>
/// <param name="SeamEdge">The shared section in the shell.</param>
public sealed record BrepTangentRolloverSheet(Brep Body, BrepEdgeId SeamEdge);

public sealed partial class Brep
{
    /// <summary>Builds the two round pieces on either side of one tangent support change and joins their sections.</summary>
    /// <param name="step">The scheduled tangent side hit.</param>
    /// <param name="offsets">The original guide and the two signed round offsets.</param>
    /// <param name="crossing">The solved crossing on the original supports.</param>
    /// <param name="startGuideParameter">The original guide station before the support change.</param>
    /// <param name="endGuideParameter">The original guide station after the support change.</param>
    /// <param name="sheet">The two-face shell and shared edge on success.</param>
    /// <param name="tolerance">The finite positive model-space allowance for fits and sewing.</param>
    /// <param name="tangencyToleranceRadians">The angular tolerance for the source edge and the sewn section, in [0, π/2].</param>
    /// <param name="cancellationToken">Cancels tracing and validation.</param>
    /// <returns>True when the two pieces share one section with agreement of the sampled normals.</returns>
    /// <remarks>Each piece is skinned from its own support pair. The guide may run in either direction.
    /// The two supplied stations must lie on opposite sides of the solved seam.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An ID, offset, guide station, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryCreateTangentBlendRolloverSheet(BlendRolloverStep step, BrepBlendEdgeOffsets offsets,
        BrepBlendRailCrossing crossing, double startGuideParameter, double endGuideParameter,
        [NotNullWhen(true)] out BrepTangentRolloverSheet? sheet, double tolerance = 1e-6,
        double tangencyToleranceRadians = .001, CancellationToken cancellationToken = default)
    {
        sheet = null;
        if (!TryPrepareTangentRollover(step, offsets, crossing, startGuideParameter, endGuideParameter,
                tolerance, tangencyToleranceRadians, cancellationToken, out var prepared))
            return false;
        sheet = prepared.Sheet;
        return true;
    }

    private sealed record PreparedTangentRollover(BrepTangentRolloverSheet Sheet, RollSkin Before, RollSkin After);

    private readonly record struct RollSkin(BrepBlendSectionContacts Contacts, RebuiltRoundRails Rails, BSplineCurve EndSection);

    private bool TryPrepareTangentRollover(BlendRolloverStep step, BrepBlendEdgeOffsets offsets,
        BrepBlendRailCrossing crossing, double start, double end, double tolerance, double tangency,
        CancellationToken cancellationToken, [NotNullWhen(true)] out PreparedTangentRollover? prepared)
    {
        var guide = RequireEdgeForQuery(offsets.Edge);
        if (!double.IsFinite(start) || !guide.Interval.Contains(start))
            throw new ArgumentOutOfRangeException(nameof(start));
        prepared = null;
        if (!TryRetraceTangentBlendRollover(step, offsets, crossing, end, out var after, tolerance, tangency, cancellationToken) ||
            Math.Sign(start - after.StartGuideParameter) != -Math.Sign(end - after.StartGuideParameter))
            return false;
        var firstChanges = crossing.Side.Face == offsets.FirstFace;
        var seam = crossing.Contacts;
        if (!firstChanges)
            seam = new(seam.OffsetCenter, seam.Second, seam.First);
        var (_, _, side) = RequireFaceEdgeUse(crossing.Side);
        try
        {
            if (!TryBuildTangentRolloverRails(guide, after.StartGuideParameter, start, seam,
                    offsets.FirstOffset, offsets.SecondOffset, firstChanges, !firstChanges, tolerance + side.Tolerance,
                    tolerance, cancellationToken, out var before) ||
                !ExactRoundBuilder.TryCreateRebuiltRoundSheet(before, tolerance, out var beforeSheet, cancellationToken: cancellationToken) ||
                !ExactRoundBuilder.TryCreateRebuiltRoundSheet(after.Rails, tolerance, out var afterSheet, cancellationToken: cancellationToken) ||
                beforeSheet.Edges.Length != 4 || afterSheet.Edges.Length != 4)
                return false;
            var sewn = BrepStitcher.IntoShell([beforeSheet, afterSheet], tolerance);
            var body = sewn.Body;
            if (sewn.StitchedEdgeCount != 1 || body.Faces.Length != 2 || body.Edges.Length != 7 ||
                body.CheckTopology(cancellationToken).Length != 0)
                return false;
            BrepEdgeId? divider = null;
            for (var i = 0; i < body.Edges.Length; i++)
            {
                var id = new BrepEdgeId(i);
                if (body.GetRadialEdgeUses(id).Length != 2)
                    continue;
                if (divider.HasValue)
                    return false;
                divider = id;
            }
            if (divider is not { } seamEdge || !IsSeam(body.GetEdge(seamEdge), seam, tolerance) ||
                body.GetEdgeSeamNormalAngle(seamEdge) is not { } angle || angle > tangency ||
                !body.CertifyTrimmedSurfaceLifts(tolerance, cancellationToken))
                return false;
            prepared = new(new(body, seamEdge), new(seam, before, EndSection(beforeSheet)),
                new(after.Seam, after.Rails, EndSection(afterSheet)));
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }

        static BSplineCurve EndSection(Brep sheet)
        {
            var support = sheet.GetFace(new(0)).Surface;
            return support.CreateIsoCurveAtU(support.DomainU.End);
        }

        static bool IsSeam(BrepEdge edge, BrepBlendSectionContacts pair, double tolerance)
        {
            var a = edge.Curve.Evaluate(edge.Interval.Min);
            var b = edge.Curve.Evaluate(edge.Interval.Max);
            return Close(a, pair.First.Point) && Close(b, pair.Second.Point) ||
                Close(a, pair.Second.Point) && Close(b, pair.First.Point);

            bool Close(Point3d first, Point3d second) => first.OffsetFrom(second).Length <= tolerance;
        }
    }
}
