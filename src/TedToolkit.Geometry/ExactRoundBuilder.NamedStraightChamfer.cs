// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the named support dimensions in SolidCore's chamfer_sides operation.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Chamfers one edge with its dimensions measured from a named support.</summary>
    /// <param name="body">The source rectangular box, qualifying open sheet, or two-cap circular solid.</param>
    /// <param name="edge">The edge between the two supports.</param>
    /// <param name="firstSupport">The incident face that receives the first setback.</param>
    /// <param name="size">The distances from <see cref="ChamferSize.FromSetbacks"/> or the distance and angle from
    /// <see cref="ChamferSize.FromDistanceAndAngle"/>, measured from the named support first.</param>
    /// <param name="chamfered">The new body on success.</param>
    /// <param name="chamferFace">The inserted planar bevel face ID on success.</param>
    /// <param name="tolerance">The positive finite model-space distance used to prove the cuts and trim lifts.</param>
    /// <returns>True when both rails and both end cuts fit the stock and the result passes full validation.</returns>
    /// <remarks>An open sheet requires equal setbacks on a shared orthogonal ruling.
    /// A full circular rim of a two-cap cylinder or frustum accepts a distance and angle.</remarks>
    /// <exception cref="ArgumentNullException">The body or size is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, face ID, or tolerance is invalid.</exception>
    public static bool TryInsertOpenChamfer(Brep body, BrepEdgeId edge, BrepFaceId firstSupport, ChamferSize size,
        [NotNullWhen(true)] out Brep? chamfered, out BrepFaceId chamferFace, double tolerance = 1e-8) =>
        TryInsertNamedOpenChamfer(body, edge, firstSupport, size, out chamfered, out chamferFace, tolerance, default,
            allowCircularAngle: true);

    /// <summary>Chamfers a named open edge and reports an angle that reaches or passes its proved opposite support.</summary>
    /// <param name="body">The source rectangular box, qualifying open sheet, or two-cap circular solid.</param>
    /// <param name="edge">The selected edge in the source body.</param>
    /// <param name="firstSupport">The incident face from which the first distance and angle are measured.</param>
    /// <param name="size">The distances or the distance and angle in named support order.</param>
    /// <param name="chamfered">The new body on success.</param>
    /// <param name="chamferFace">The bevel face on success.</param>
    /// <param name="refusal">The exclusive angle bound when the proved support wedge refuses the requested angle.</param>
    /// <param name="tolerance">The finite positive model distance for checking the cuts and trim lifts.</param>
    /// <param name="cancellationToken">Cancels construction and verification.</param>
    /// <returns>True when the chamfer builds and passes full validation.</returns>
    /// <exception cref="ArgumentNullException">The body or size is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An edge, face ID, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryInsertOpenChamferWithRefusal(Brep body, BrepEdgeId edge, BrepFaceId firstSupport, ChamferSize size,
        [NotNullWhen(true)] out Brep? chamfered, out BrepFaceId chamferFace, out BrepChamferAngleTooLargeRefusal? refusal,
        double tolerance = 1e-8, CancellationToken cancellationToken = default) =>
        TryInsertNamedOpenChamferCore(body, edge, firstSupport, size, reportAngle: true, allowCircularAngle: true, out chamfered, out chamferFace,
            out refusal, tolerance, cancellationToken);

    internal static bool TryInsertNamedOpenChamfer(Brep body, BrepEdgeId edge, BrepFaceId firstSupport, ChamferSize size,
        [NotNullWhen(true)] out Brep? chamfered, out BrepFaceId chamferFace, double tolerance, CancellationToken cancellationToken,
        bool allowCircularAngle = false) =>
        TryInsertNamedOpenChamferCore(body, edge, firstSupport, size, reportAngle: false, allowCircularAngle, out chamfered, out chamferFace,
            out _, tolerance, cancellationToken);

    private static bool TryInsertNamedOpenChamferCore(Brep body, BrepEdgeId edge, BrepFaceId firstSupport, ChamferSize size,
        bool reportAngle, bool allowCircularAngle, [NotNullWhen(true)] out Brep? chamfered, out BrepFaceId chamferFace,
        out BrepChamferAngleTooLargeRefusal? refusal, double tolerance, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(size);
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)edge.Index >= (uint)body.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        if ((uint)firstSupport.Index >= (uint)body.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(firstSupport));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        chamfered = null;
        chamferFace = default;
        refusal = null;

        try
        {
            if (body.Regions is [{ IsExterior: true }] && size.KnifeOffset is { } setback &&
                body.GetRadialEdgeUses(edge) is [var first, var second] && (first.Face == firstSupport || second.Face == firstSupport))
                return body.TryChamferOpenSheetRuling(edge, setback, tolerance, cancellationToken, out chamfered, out chamferFace);

            var guide = body.GetEdge(edge);
            if (allowCircularAngle && guide.StartVertex is { } vertex && guide.EndVertex == vertex &&
                size.MeasureAt(Math.PI / 2) is AngledChamfer angle)
                return TryInsertNamedCircularAngleChamfer(body, edge, vertex, firstSupport, size, angle.AngleRadians,
                    reportAngle, tolerance, cancellationToken, out chamfered, out chamferFace, out refusal);

            if (!HasRectangularChamferTopology(body, edge, tolerance) ||
                body.GetEdge(edge).RayTraversalIsReversed ||
                body.Edges.ToArray().Any(item => item is not { Curve: LineSegment3d, CurveLabel: null, MassAttribute: null,
                    IsNativeBareLine: null } || item.Interval != new ParameterInterval(0, 1)) ||
                body.Vertices.ToArray().Any(vertex => vertex.MassAttribute is not null) ||
                body.Faces.ToArray().Any(face => face is not { Plane: not null, SurfaceLabel: null, ProceduralBlend: null,
                    ProceduralSweep: null, DraftedSurface: null, NativeScrewProvenance: null }) ||
                !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;

            var prepared = reportAngle ? body.TryPrepareChamfer(edge, firstSupport, size, out var preparation, out refusal) :
                body.TryPrepareChamfer(edge, firstSupport, size, out preparation);
            if (!prepared || preparation.Definition is not { } definition || definition is not (SetbackChamfer or AngledChamfer))
                return false;

            var (firstDistance, secondDistance) = definition.GetSetbacks();
            if (!(firstDistance > tolerance && secondDistance > tolerance))
                return false;
            var named = new NamedStraightChamfer(firstSupport, firstDistance, secondDistance);
            if (!TryInsertOpenBlendCore(body, edge, firstDistance, chamfer: true, out var candidate, tolerance,
                    certifyPlanarSelection: false, out _, cancellationToken, named) ||
                !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid || candidate.GetMaterialCensus() != (1, 0))
                return false;
            for (var i = 0; i < candidate.Edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var changed = candidate.Edges[i];
                if (i < body.Edges.Length && i != edge.Index && changed.RayTraversalIsReversed != body.Edges[i].RayTraversalIsReversed)
                    return false;
                if (i < body.Edges.Length && ReferenceEquals(changed.Curve, body.Edges[i].Curve))
                    continue;
                var limit = body.Tolerance > 0 ? Math.Min(tolerance, body.Tolerance) : tolerance;
                if (changed.Tolerance > 0)
                    limit = Math.Min(limit, changed.Tolerance);
                foreach (var use in candidate.GetRadialEdgeUses(new(i)))
                {
                    var zone = candidate.GetFace(use.Face).Tolerance;
                    if (zone > 0)
                        limit = Math.Min(limit, zone);
                }
                if (!candidate.TryBoundEdgeTrimGap(new(i), limit, out _, cancellationToken))
                    return false;
            }

            chamfered = candidate;
            chamferFace = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private readonly record struct NamedStraightChamfer(BrepFaceId FirstSupport, double FirstSetback, double SecondSetback);
}
